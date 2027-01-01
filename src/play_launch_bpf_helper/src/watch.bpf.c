/* Runs at every context switch and adds up what the plan does not have on the
 * CPUs real-time nodes use. It never sends an event: play_launch reads totals,
 * so nothing is lost when a buffer fills.
 *
 * Adds about 60 ns to a switch with a warm cache and 150 ns with a cold one
 * (docs/design/linux-guarantee-chain.md, section 3). Measure again after a
 * change.
 *
 * The struct layouts below are read by src/watch.rs.
 */
typedef int s32;
typedef unsigned int u32;
typedef unsigned long long u64;

#define SEC(name) __attribute__((section(name), used))
#define __uint(name, value) int(*name)[value]
#define __type(name, value) typeof(value) *name

#define BPF_MAP_TYPE_ARRAY 2
#define BPF_F_MMAPABLE (1U << 10)
/* __builtin_preserve_field_info's kind: whether the running kernel has it. */
#define BPF_FIELD_EXISTS 2

static void *(*bpf_map_lookup_elem)(void *map, const void *key) = (void *)1;
static u64 (*bpf_ktime_get_ns)(void) = (void *)5;
static u32 (*bpf_get_smp_processor_id)(void) = (void *)8;

/* Fields are found by name in the running kernel's BTF. */
typedef struct {
	long long counter;
} atomic_long_t;

struct rw_semaphore {
	atomic_long_t count;
} __attribute__((preserve_access_index));

struct mm_struct {
	struct rw_semaphore mmap_lock;
} __attribute__((preserve_access_index));

struct task_struct {
	int pid;
	int tgid;
	int prio;
	unsigned int __state;
	unsigned int flags;
	struct mm_struct *mm;
} __attribute__((preserve_access_index));

/* include/linux/sched.h: in direct reclaim (and kswapd), the same value from
 * 2.6 to 6.x. */
#define PF_MEMALLOC 0x00000800
/* include/linux/sched.h; TASK_KILLABLE has it too. */
#define TASK_UNINTERRUPTIBLE 0x0002
/* kernel/locking/rwsem.c: a writer holds it; someone waits for it. */
#define RWSEM_WRITER_LOCKED (1UL << 0)
#define RWSEM_FLAG_WAITERS (1UL << 1)

/* Why a planned real-time thread gave up the CPU (#636), for the sleeps a
 * plain lock's section must not have. An interruptible sleep (a futex, a
 * condition variable, a timed sleep, a socket) is not recorded: the reader
 * takes a blocked hold with no record in its window, on a CPU whose record
 * was complete, as one. */
#define SLEPT_RECLAIM 1  /* PF_MEMALLOC: direct reclaim */
#define SLEPT_MMAP_LOCK 2 /* its mm's mmap_lock had a writer and waiters */
#define SLEPT_UNINTERRUPTIBLE 3 /* any other uninterruptible sleep (I/O...) */

/* Below this a priority is real-time or deadline (MAX_RT_PRIO). */
#define FIRST_ORDINARY_PRIO 100
#define SLOTS 64
/* How many slots a thread tries, from the one its id hashes to: all of them,
 * as before #229. The scan is unrolled (see slot_of), so this sets the
 * program's size: 64 gives 3062 instruction slots with clang 14 -O2 -mcpu=v3,
 * under the 4096 a loader the kernel does not count as bpf_capable may load,
 * and loaded on 5.15 aarch64. Any growth (more slots, more work per slot)
 * must stay under 4096: `just check-bpf-loops` refuses a program over it. */
#define PROBES SLOTS
/* A slot whose thread has not run for this long can be given to another:
 * the thread has most likely ended. play_launch reads every 5 s and keeps
 * what a slot counted, so two readings pass before it is reused. */
#define STALE_NS (10ULL * 1000 * 1000 * 1000)

/* A real-time thread that is not in the plan. */
struct slot {
	u32 tid;
	u32 tgid;
	s32 prio;
	u32 runs;
	u64 ns;
	u64 max_ns;
	/* When it last ran. */
	u64 last;
};

/* `struct cpu`'s `watched`: this CPU is watched; a measurement run is on
 * (set on every CPU, so the switch program reads it with no lookup of its
 * own). */
#define WATCHED 1
#define MEASURING 2
struct cpu {
	u32 watched;
	/* The unplanned thread on the CPU now; 0 for a planned one or idle. */
	u32 tid;
	u32 tgid;
	s32 prio;
	u64 since;
	u64 ordinary_ns;
	/* Real-time time of threads that found no slot, and their longest run. */
	u64 lost_ns;
	u64 lost_max_ns;
	/* A planned real-time thread was ready, and an ordinary one or idle ran:
	 * the kernel's real-time throttling. */
	u64 displaced_since;
	u64 displaced_ns;
	u64 displaced;
	struct slot slots[SLOTS];
};

/* The uncommon sleeps of planned threads, per CPU (#636). `head` counts
 * every record written; the reader tells an overwrite from it. */
#define SLEEPS 256
struct sleep {
	u32 tid;
	u32 why;
	u64 ns;
};

struct sleeps {
	u64 head;
	struct sleep ring[SLEEPS];
};

/* src/watch.rs asserts the same numbers. */
_Static_assert(sizeof(struct slot) == 40, "struct slot changed");
_Static_assert(sizeof(struct cpu) == 72 + 40 * SLOTS, "struct cpu changed");
_Static_assert(sizeof(struct sleeps) == 8 + 16 * SLEEPS, "struct sleeps changed");

struct {
	__uint(type, BPF_MAP_TYPE_ARRAY);
	__uint(max_entries, 1024);
	__uint(map_flags, BPF_F_MMAPABLE);
	__type(key, u32);
	__type(value, struct cpu);
} cpus SEC(".maps");

struct {
	__uint(type, BPF_MAP_TYPE_ARRAY);
	__uint(max_entries, 1024);
	__uint(map_flags, BPF_F_MMAPABLE);
	__type(key, u32);
	__type(value, struct sleeps);
} sleeps SEC(".maps");

/* One bit per process id the kernel can give (PID_MAX_LIMIT is 2^22). */
struct {
	__uint(type, BPF_MAP_TYPE_ARRAY);
	__uint(max_entries, 1 << 16);
	__uint(map_flags, BPF_F_MMAPABLE);
	__type(key, u32);
	__type(value, u64);
} planned SEC(".maps");

static __attribute__((always_inline)) int is_planned(u32 tgid)
{
	u32 word = tgid >> 6;
	u64 *bits = bpf_map_lookup_elem(&planned, &word);

	return bits && (*bits >> (tgid & 63)) & 1;
}

/* The thread's slot, else the first free one after it, else the first one
 * that can be given back: its process has entered the plan (its time there
 * is judged no longer) or its thread has not run for STALE_NS. Slots are
 * never emptied, only reused, so no free slot comes before a thread's own
 * in the order they are tried, and nothing after the first free one counts.
 *
 * The scan tries PROBES slots with a constant bound and no early exit, so
 * clang unrolls it and the program has no back-edge: Linux 5.15 refused the
 * loop it replaced ("back-edge from insn 38 to 39", play_launch #229), and
 * bpf_loop needs 5.17. `just check` refuses a loop in the object
 * (scripts/bpf_cfg_acyclic.py). Once the thread's own slot or a free one is
 * found, the rest of the scan only tests a flag and skips; is_planned is
 * asked only before that. The flags are indexes, not pointers: with two
 * pointer flags clang ORed them, and 5.15 refused that ("R4 bitwise operator
 * |= on pointer prohibited"). */
static __attribute__((always_inline)) struct slot *slot_of(struct cpu *c, u64 now)
{
	u32 i, at = SLOTS, reuse = SLOTS, found = 0;
	struct slot *s;

#pragma unroll
	for (i = 0; i < PROBES; i++) {
		u32 k = (c->tid + i) & (SLOTS - 1);

		if (found)
			continue;
		s = &c->slots[k];
		if (s->tid == c->tid && s->tgid == c->tgid) {
			found = 1;
			at = k;
		} else if (!s->tid) {
			found = 2;
			at = k;
		} else if (reuse == SLOTS &&
			   (now - s->last > STALE_NS || is_planned(s->tgid))) {
			reuse = k;
		}
	}
	if (found == 1)
		return &c->slots[at & (SLOTS - 1)];
	if (reuse == SLOTS)
		reuse = at;
	if (reuse >= SLOTS)
		return 0;
	s = &c->slots[reuse & (SLOTS - 1)];
	s->runs = 0;
	s->ns = 0;
	s->max_ns = 0;
	return s;
}

static __attribute__((always_inline)) void add_run(struct cpu *c, u64 ns, u64 now)
{
	struct slot *s;

	if (c->prio >= FIRST_ORDINARY_PRIO) {
		c->ordinary_ns += ns;
		return;
	}
	s = slot_of(c, now);
	if (!s) {
		c->lost_ns += ns;
		if (ns > c->lost_max_ns)
			c->lost_max_ns = ns;
		return;
	}
	s->tgid = c->tgid;
	s->prio = c->prio;
	s->runs++;
	s->ns += ns;
	if (ns > s->max_ns)
		s->max_ns = ns;
	s->last = now;
	s->tid = c->tid;
}

/* The jobs of the planned processes' middleware threads (#628). For each
 * thread of a planned process, the system calls it made and, for each call
 * that can end a job (a blocking receive, a timed sleep, a wait), the jobs
 * that call would cut: a job runs from one return of the call to the next
 * entry into it, and costs the thread's CPU time in between. The reader
 * decides, from the census, which call ends the thread's jobs; this keeps
 * the figures for every candidate, so nothing is decided here by a name.
 *
 * The two system-call programs run on EVERY system call of the host, so they
 * are attached only for a measurement run (`Start { syscalls }`), and an
 * unplanned caller leaves after one lookup. Measured (+86 ns a call for an
 * unplanned caller, +146 ns for a planned one, on one host) in
 * docs/design/middleware-locks.md; measure again after a change. */
#define CALL_SLOTS 4096
#define FDS 4
#define ETIMEDOUT 110
/* A system call's first two arguments, from the tracepoint's user
 * registers, and the call numbers below, differ by architecture; build.rs
 * names the target's (__TARGET_ARCH_x86 or __TARGET_ARCH_arm64), and any
 * other is refused here rather than cut jobs at the wrong calls. */
#if defined(__TARGET_ARCH_x86)
struct pt_regs {
	unsigned long di;
	unsigned long si;
} __attribute__((preserve_access_index));
#define ARG0(r) ((r)->di)
#define ARG1(r) ((r)->si)
#elif defined(__TARGET_ARCH_arm64)
/* arch/arm64/include/asm/ptrace.h: x0 to x30 first; at sys_enter x0 still
 * holds the first argument (orig_x0 keeps it past the return). */
struct pt_regs {
	unsigned long regs[31];
} __attribute__((preserve_access_index));
#define ARG0(r) ((r)->regs[0])
#define ARG1(r) ((r)->regs[1])
#else
#error "watch.bpf.c knows the system calls of x86_64 and aarch64 only"
#endif
/* FUTEX_WAIT and FUTEX_WAIT_BITSET, less FUTEX_PRIVATE_FLAG and
 * FUTEX_CLOCK_REALTIME: only a wait can end a job. */
#define FUTEX_CMD_MASK 0x7f
#define FUTEX_WAIT 0
#define FUTEX_WAIT_BITSET 9
/* Candidate calls that can end a job, x86_64 numbers (the reader maps them;
 * another architecture's are other numbers, and a thread whose blocking
 * call is none of these is unclassified). */
#define CANDIDATES 12
/* The candidate's index + 1, or 0. A switch, not a table: a constant
 * array would be global data, a map of its own. */
static __attribute__((always_inline)) u32 candidate(u32 nr)
{
	switch (nr) {
	/* BEGIN x86_64: arch/x86/entry/syscalls/syscall_64.tbl */
#if defined(__TARGET_ARCH_x86)
	case 47: return 1;   /* recvmsg */
	case 45: return 2;   /* recvfrom */
	case 299: return 3;  /* recvmmsg */
	case 232: return 4;  /* epoll_wait */
	case 281: return 5;  /* epoll_pwait */
	case 7: return 6;    /* poll */
	case 271: return 7;  /* ppoll */
	case 23: return 8;   /* select */
	case 270: return 9;  /* pselect6 */
	case 230: return 10; /* clock_nanosleep */
	case 35: return 11;  /* nanosleep */
	case 202: return 12; /* futex */
	/* END x86_64 */
#elif defined(__TARGET_ARCH_arm64)
	/* BEGIN aarch64: include/uapi/asm-generic/unistd.h, which has no
	 * epoll_wait, poll or select (libc calls epoll_pwait, ppoll and
	 * pselect6), so candidates 4, 6 and 8 never occur. */
	case 212: return 1;  /* recvmsg */
	case 207: return 2;  /* recvfrom */
	case 243: return 3;  /* recvmmsg */
	case 22: return 5;   /* epoll_pwait */
	case 73: return 7;   /* ppoll */
	case 72: return 9;   /* pselect6 */
	case 115: return 10; /* clock_nanosleep */
	case 101: return 11; /* nanosleep */
	case 98: return 12;  /* futex */
	/* END aarch64 */
#endif
	default: return 0;
	}
}

struct cut {
	u64 entered;      /* calls of it */
	u64 blocked_ns;   /* time inside it */
	u64 jobs;         /* jobs it cut: a return, then an entry */
	u64 cost_sum;     /* CPU time of those jobs */
	u64 cost_max;
	u64 calls_max;    /* the most system calls in one job, itself included */
	u64 gap_max;      /* the longest and shortest time between two returns */
	u64 gap_min;
	u64 ret_at;       /* its last return, CLOCK_MONOTONIC; 0 before one */
	u64 ret_cpu;      /* the thread's CPU time then */
	u64 ret_calls;    /* its system calls then */
	u64 received;     /* for a receive: messages its returns gave */
	/* Its returns by value: above 0 (a receive's bytes, a poll's ready
	 * descriptors), 0 (a wait woken, a poll timed out), -ETIMEDOUT (a timed
	 * wait that timed out), another error. */
	u64 ret_positive;
	u64 ret_zero;
	u64 ret_timed_out;
	u64 ret_error;
};

struct call {
	u32 tid;
	u32 tgid;
	u32 nr;           /* the call in progress */
	u32 cand;         /* its candidate index + 1, 0 for none */
	u64 enter;        /* when it entered; 0 outside a call */
	u64 calls;        /* system calls entered */
	u64 other;        /* of which no candidate */
	u64 cpu_ns;       /* CPU time while measured, up to its last switch out */
	u64 on_since;     /* when it last came on a CPU; 0 while off */
	s32 fd;           /* the descriptor of the receive in progress */
	u32 fd_pad;
	u32 fds[FDS];     /* the descriptors it received on, + 1 (0: none) */
	u64 fd_received[FDS];
	u64 fd_overflow;  /* messages on a descriptor no place was left for */
	struct cut cut[CANDIDATES];
};

struct {
	__uint(type, BPF_MAP_TYPE_ARRAY);
	__uint(max_entries, CALL_SLOTS);
	__uint(map_flags, BPF_F_MMAPABLE);
	__type(key, u32);
	__type(value, struct call);
} calls SEC(".maps");

/* [0]: unused (MEASURING in `struct cpu` says a run is on); [1]: events of
 * threads that found no free place; [2]: a planned process left out
 * (play_launch's own). */
struct {
	__uint(type, BPF_MAP_TYPE_ARRAY);
	__uint(max_entries, 3);
	__uint(map_flags, BPF_F_MMAPABLE);
	__type(key, u32);
	__type(value, u64);
} measuring SEC(".maps");

static u64 (*bpf_get_current_pid_tgid)(void) = (void *)14;

/* The thread's slot: the first of CALL_PROBES from the one its id hashes to
 * that holds it, else the first free one; none where all are held by others.
 * A slot is never given back: a measurement run is short, and a slot is too
 * large to clear here (no memset in a program). */
#define CALL_PROBES 8
static __attribute__((always_inline)) struct call *call_of(u32 tid, u32 tgid)
{
	u32 i, free = CALL_PROBES, found = CALL_PROBES, two = 2;
	u64 *skip = bpf_map_lookup_elem(&measuring, &two);
	struct call *c;

	if (skip && *skip == tgid)
		return 0;

#pragma unroll
	for (i = 0; i < CALL_PROBES; i++) {
		u32 k = (tid + i) & (CALL_SLOTS - 1);

		if (found < CALL_PROBES)
			continue;
		c = bpf_map_lookup_elem(&calls, &k);
		if (!c)
			continue;
		if (c->tid == tid && c->tgid == tgid)
			found = i;
		else if (free == CALL_PROBES && !c->tid)
			free = i;
	}
	if (found == CALL_PROBES) {
		if (free == CALL_PROBES) {
			u32 one = 1;
			u64 *clash = bpf_map_lookup_elem(&measuring, &one);

			if (clash)
				__sync_fetch_and_add(clash, 1);
			return 0;
		}
		found = free;
	}
	u32 k = (tid + found) & (CALL_SLOTS - 1);

	c = bpf_map_lookup_elem(&calls, &k);
	if (!c)
		return 0;
	if (!c->tid) {
		c->tid = tid;
		c->tgid = tgid;
	}
	return c->tid == tid && c->tgid == tgid ? c : 0;
}

static __attribute__((always_inline)) u64 cpu_now(struct call *c, u64 now)
{
	return c->cpu_ns + (c->on_since ? now - c->on_since : 0);
}

SEC("tp_btf/sched_switch")
int watch(u64 *ctx)
{
	int preempted = (int)ctx[0];
	struct task_struct *prev = (void *)ctx[1];
	struct task_struct *next = (void *)ctx[2];
	u32 id = bpf_get_smp_processor_id();
	struct cpu *c = bpf_map_lookup_elem(&cpus, &id);
	int next_ordinary;
	u64 now;

	if (!c)
		return 0;
	/* A measurement run (#628): the CPU time of each planned thread, from
	 * its switches on and off every CPU, watched or not. */
	{
		if (c->watched & MEASURING) {
			u64 t = bpf_ktime_get_ns();

			if (prev->pid && is_planned(prev->tgid)) {
				struct call *p = call_of(prev->pid, prev->tgid);

				if (p && p->on_since) {
					p->cpu_ns += t - p->on_since;
					p->on_since = 0;
				}
			}
			if (next->pid && is_planned(next->tgid)) {
				struct call *n = call_of(next->pid, next->tgid);

				if (n)
					n->on_since = t;
			}
		}
	}

	if (!(c->watched & WATCHED))
		return 0;

	now = bpf_ktime_get_ns();
	if (c->tid && c->since)
		add_run(c, now - c->since, now);

	next_ordinary = next->prio >= FIRST_ORDINARY_PRIO;
	if (c->displaced_since && !next_ordinary) {
		c->displaced_ns += now - c->displaced_since;
		c->displaced_since = 0;
	}
	if (next_ordinary && prev->prio < FIRST_ORDINARY_PRIO &&
	    (preempted || !prev->__state) && is_planned(prev->tgid)) {
		c->displaced++;
		c->displaced_since = now;
	}

	/* A planned thread that gave up the CPU itself: why, when uncommon. The
	 * mmap_lock word is read as the switch happens, a snapshot that another
	 * CPU may change at once. */
	if (!preempted && (prev->__state & TASK_UNINTERRUPTIBLE) && prev->pid &&
	    is_planned(prev->tgid)) {
		struct sleeps *r = bpf_map_lookup_elem(&sleeps, &id);
		struct mm_struct *mm = prev->mm;
		long long lock = 0;

		/* PREEMPT_RT's rw_semaphore is an rwbase_rt with no `count`: there
		 * the field is absent, the read is left out, and such a sleep counts
		 * as another uninterruptible one. */
		if (mm && __builtin_preserve_field_info(mm->mmap_lock.count, BPF_FIELD_EXISTS))
			lock = mm->mmap_lock.count.counter;
		u32 why = SLEPT_UNINTERRUPTIBLE;

		if (prev->flags & PF_MEMALLOC)
			why = SLEPT_RECLAIM;
		else if ((lock & RWSEM_WRITER_LOCKED) && (lock & RWSEM_FLAG_WAITERS))
			why = SLEPT_MMAP_LOCK;
		if (r) {
			struct sleep *e = &r->ring[r->head & (SLEEPS - 1)];

			e->tid = prev->pid;
			e->why = why;
			e->ns = now;
			r->head++;
		}
	}

	c->tid = next->pid && !is_planned(next->tgid) ? next->pid : 0;
	c->tgid = next->tgid;
	c->prio = next->prio;
	c->since = now;
	return 0;
}

SEC("tp_btf/sys_enter")
int jobs_enter(u64 *ctx)
{
	u64 id = bpf_get_current_pid_tgid();
	struct call *c;
	struct pt_regs *regs = (struct pt_regs *)ctx[0];
	u32 nr = (u32)ctx[1], k, cand = candidate(nr);
	u64 now;

	/* A futex call that is not a wait (a wake, a requeue) ends nothing. */
	if (cand == 12) {
		u32 op = (u32)ARG1(regs) & FUTEX_CMD_MASK;

		if (op != FUTEX_WAIT && op != FUTEX_WAIT_BITSET)
			cand = 0;
	}

	if (!is_planned(id >> 32))
		return 0;
	c = call_of((u32)id, id >> 32);
	if (!c)
		return 0;
	now = bpf_ktime_get_ns();
	/* It is on a CPU now; a thread that ran since before the measurement
	 * began has not been switched on since. */
	if (!c->on_since)
		c->on_since = now;
	c->calls++;
	c->nr = nr;
	c->cand = cand;
	c->enter = now;
	c->fd = cand >= 1 && cand <= 3 ? (s32)ARG0(regs) : -1;
	if (!cand) {
		c->other++;
		return 0;
	}
	k = cand - 1;
	if (k >= CANDIDATES)
		return 0;
	struct cut *u = &c->cut[k];

	u->entered++;
	if (u->ret_at) {
		u64 cost = cpu_now(c, now) - u->ret_cpu;
		u64 n = c->calls - u->ret_calls;

		u->jobs++;
		u->cost_sum += cost;
		if (cost > u->cost_max)
			u->cost_max = cost;
		if (n > u->calls_max)
			u->calls_max = n;
	}
	return 0;
}

SEC("tp_btf/sys_exit")
int jobs_exit(u64 *ctx)
{
	u64 id = bpf_get_current_pid_tgid();
	struct call *c;
	long ret = (long)ctx[1];
	u64 now, k;

	if (!is_planned(id >> 32))
		return 0;
	c = call_of((u32)id, id >> 32);
	if (!c || !c->enter)
		return 0;
	now = bpf_ktime_get_ns();
	if (!c->on_since)
		c->on_since = now;
	if (c->cand) {
		k = c->cand - 1;
		if (k >= CANDIDATES)
			goto out;
		struct cut *u = &c->cut[k];

		u->blocked_ns += now - c->enter;
		if (u->ret_at) {
			u64 gap = now - u->ret_at;

			if (gap > u->gap_max)
				u->gap_max = gap;
			if (!u->gap_min || gap < u->gap_min)
				u->gap_min = gap;
		}
		if (ret > 0)
			u->ret_positive++;
		else if (ret == 0)
			u->ret_zero++;
		else if (ret == -ETIMEDOUT)
			u->ret_timed_out++;
		else
			u->ret_error++;
		/* recvmsg, recvfrom: one message a return; recvmmsg: its count. */
		if (ret > 0 && k < 3) {
			u64 n = k == 2 ? (u64)ret : 1;
			u32 want = (u32)c->fd + 1, i, at = FDS;

			u->received += n;
#pragma unroll
			for (i = 0; i < FDS; i++)
				if (at == FDS && (c->fds[i] == want || !c->fds[i]))
					at = i;
			if (at < FDS) {
				c->fds[at] = want;
				c->fd_received[at] += n;
			} else {
				c->fd_overflow += n;
			}
		}
		u->ret_at = now;
		u->ret_cpu = cpu_now(c, now);
		u->ret_calls = c->calls;
	}
out:
	c->enter = 0;
	return 0;
}

char LICENSE[] SEC("license") = "GPL";
