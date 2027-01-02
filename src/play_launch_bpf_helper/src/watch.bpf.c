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

struct cpumask {
	unsigned long bits[1];
} __attribute__((preserve_access_index));

struct task_struct {
	int pid;
	int tgid;
	int prio;
	unsigned int __state;
	unsigned int flags;
	struct mm_struct *mm;
	int nr_cpus_allowed;
	const struct cpumask *cpus_ptr;
	char comm[16];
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

#define WAKERS 8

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
	/* Who woke its futex waits (#684). `jobs_wakeup` names the thread that
	 * woke it while it was in a futex wait; a return of 0, the only one a
	 * wake gives, is charged to that thread. The kernel wakes from the
	 * waker's own context (futex_wake's wake_q, a requeue's later wake, an
	 * unlock_pi), so the waker is whoever runs then, whichever address it
	 * acted on, and each waiter one FUTEX_WAKE releases is charged to it. */
	u32 woken_by;     /* the thread that woke the wait in progress, 0 none */
	u32 woken_by_tgid;
	u32 waker_tid[WAKERS];
	u32 waker_tgid[WAKERS];
	u64 waker_count[WAKERS];
	u64 waker_overflow;   /* wakes by a waker no place was left for */
	u64 waker_unknown;    /* returns of 0 no wakeup was seen for */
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
	c->woken_by = 0;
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

/* The thread's slot if it has one; never takes a free one. */
static __attribute__((always_inline)) struct call *call_find(u32 tid, u32 tgid)
{
	u32 i;
	struct call *c, *found = 0;

#pragma unroll
	for (i = 0; i < CALL_PROBES; i++) {
		u32 k = (tid + i) & (CALL_SLOTS - 1);

		if (found)
			continue;
		c = bpf_map_lookup_elem(&calls, &k);
		if (c && c->tid == tid && c->tgid == tgid)
			found = c;
	}
	return found;
}

static __attribute__((always_inline)) void charge_waker(struct call *c)
{
	u32 i, at = WAKERS, tid = c->woken_by, tgid = c->woken_by_tgid;

	if (!tid) {
		c->waker_unknown++;
		return;
	}
#pragma unroll
	for (i = 0; i < WAKERS; i++)
		if (at == WAKERS && ((c->waker_tid[i] == tid && c->waker_tgid[i] == tgid) ||
				     !c->waker_tid[i]))
			at = i;
	if (at < WAKERS) {
		c->waker_tid[at] = tid;
		c->waker_tgid[at] = tgid;
		c->waker_count[at]++;
	} else {
		c->waker_overflow++;
	}
	c->woken_by = 0;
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
		/* A futex wait that returned 0 was woken by another thread's wake;
		 * a timeout, EAGAIN or EINTR had no waker, and is counted above
		 * only. */
		if (k == 11 && ret == 0)
			charge_waker(c);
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

/* include/linux/futex.h's private struct futex_q: the queued waiter. */
struct futex_q {
	struct task_struct *task;
} __attribute__((preserve_access_index));

static long (*bpf_probe_read_kernel)(void *dst, u32 size, const void *src) = (void *)113;

static __attribute__((always_inline)) void name_waker(u32 tid, u32 tgid)
{
	struct call *c;
	u64 id;

	if (!is_planned(tgid))
		return;
	c = call_find(tid, tgid);
	if (!c || !c->enter || c->cand != 12)
		return;
	id = bpf_get_current_pid_tgid();
	c->woken_by_tgid = id >> 32;
	c->woken_by = (u32)id;
}

/* Who wakes a planned thread in a futex wait (#684), where the kernel lets
 * a probe on the step that wakes it: futex_wake_mark (from 5.16;
 * mark_wake_futex before) takes a waiter off its futex, in the waker's
 * context and under the futex's lock, for FUTEX_WAKE, WAKE_BITSET, WAKE_OP
 * and the wake part of a requeue. It runs before the waiter can see itself
 * woken, so a waiter that notices before it sleeps, and returns 0 with no
 * wakeup of its own, is still charged. */
SEC("kprobe/futex_wake_mark")
int jobs_wake_mark(struct pt_regs *regs)
{
	struct futex_q *q = (struct futex_q *)ARG1(regs);
	struct task_struct *p = 0;
	int tid = 0, tgid = 0;

	if (bpf_probe_read_kernel(&p, sizeof(p), &q->task) || !p)
		return 0;
	if (bpf_probe_read_kernel(&tid, sizeof(tid), &p->pid) ||
	    bpf_probe_read_kernel(&tgid, sizeof(tgid), &p->tgid))
		return 0;
	name_waker(tid, tgid);
	return 0;
}

/* Where that probe cannot attach: who wakes a planned thread in a futex
 * wait (#684), from its wakeup. sched_waking runs at
 * the start of try_to_wake_up, in the waker's context, so the current thread
 * is the waker. sched_wakeup would not do: for a thread asleep on another
 * CPU the kernel queues the wakeup there (ttwu_queue_wakelist) and traces
 * sched_wakeup from that CPU, where the current thread is whatever ran
 * there, often the idle task. A wakeup from interrupt context (a wait's
 * timeout) names whatever ran; its wait returns -ETIMEDOUT, which is not
 * charged. The last wakeup before the return wins, so a spurious one is
 * replaced by the wake that unqueued the wait. A waker takes the waiter off
 * its futex before it wakes it, so a waiter that notices before it sleeps
 * returns 0 with no wakeup seen: counted as `waker_unknown`, never guessed. */
SEC("tp_btf/sched_waking")
int jobs_wakeup(u64 *ctx)
{
	struct task_struct *p = (struct task_struct *)ctx[0];

	name_waker(p->pid, p->tgid);
	return 0;
}

/* The dispatch lag of planned real-time threads that may run on several CPUs
 * (#653), and the interrupt time on those CPUs, for a measurement run
 * (`Start { dispatch }`). ros-contract's format 12 cluster case states a lag
 * Delta: how late the dispatcher may see a release or a freed CPU. A run
 * cannot prove that Delta holds; it can refute it, and that is what this
 * records.
 *
 * A thread waits from its wakeup (sched_wakeup, or sched_wakeup_new for its
 * first job), or from a switch that took it off a CPU while it could still
 * run, until a switch puts it on one. While it waits, it is starved from the
 * first moment a CPU of its affinity set, read at that wakeup, runs less
 * urgent work or is idle; equal priority is NOT less urgent, as in format 12,
 * which lets a thread of the same priority run to its end. Its lag is from
 * then until it runs: the starved time is never ended early when the set
 * fills again, so the figure is never shorter than format 12's lag, and can
 * only make a check fail.
 *
 * Nothing is dropped silently: a wait that finds no place in the table of
 * waiting threads is counted against its thread, and that thread's figure is
 * incomplete. A CPU numbered 64 or above is not watched, and counted. */
#define LAG_WAITING 16
#define LAG_THREADS 128
#define LAG_THREAD_PROBES 8
#define LAG_CPUS 64
/* What a CPU running nothing (its idle task) is, for the comparison: less
 * urgent than any priority. src/watch.rs writes it into every slot of
 * `cpu_prio` before the programs count, so a CPU that has not switched since
 * they attached reads as idle (over-counting until its first switch), not
 * as the zero a fresh map holds, the most urgent priority. */
#define LAG_IDLE_PRIO 1000
#define IRQS 1024
#define SOFTIRQS 16
/* The bins interrupt time is added up in: each CPU's busiest bin and its
 * busiest two adjacent bins. Any 10 ms window lies in two adjacent bins, so
 * the busiest pair is never less than the busiest sliding window. */
#define IRQ_BIN_NS (10ULL * 1000 * 1000)

/* `irq_src` kinds, as the reader names them. */
#define IRQ_HARD 1     /* a hard interrupt's handler (its primary part) */
#define IRQ_SOFT 2     /* a softirq, run where it was raised or on exit */
#define IRQ_THREAD 3   /* an irq/N thread: a threaded handler (PREEMPT_RT) */
#define IRQ_KSOFTIRQD 4 /* ksoftirqd/N: softirqs deferred to a thread */
#define IRQ_KTIMERS 5  /* ktimers/N: PREEMPT_RT's timer softirq thread */

struct waiting {
	u32 tid;
	u32 tgid;
	s32 prio;
	u32 pad;
	u64 mask;
	u64 ready_at;
	u64 starved_since;
};

struct lag_thread {
	u32 tid;
	u32 tgid;
	/* Its affinity at its last wakeup, and how often that changed. */
	u64 mask;
	u64 mask_changes;
	u64 waits;
	/* Waits in which it was starved, their longest and total lag. */
	u64 starved;
	u64 max_ns;
	u64 sum_ns;
	/* Waits that found the table of waiting threads full. */
	u64 overflows;
	/* Waits starved from their start: a CPU of the set ran less urgent work
	 * or nothing at the wakeup itself. */
	u64 starved_at_wake;
};

struct irq_src {
	u64 count;
	u64 max_ns;
	u64 sum_ns;
};

struct irq_cpu {
	u64 hard_since;
	u64 soft_since;
	u32 hard_irq;
	u32 soft_vec;
	/* An interrupt thread on the CPU now: since when, its kind and irq. */
	u64 thread_since;
	u32 thread_kind;
	u32 thread_irq;
	u64 bin;
	u64 bin_ns;
	u64 prev_ns;
	u64 busiest_bin_ns;
	u64 busiest_pair_ns;
	u64 total_ns;
};

struct lag {
	u32 on;
	u32 pad;
	/* The CPUs whose interrupt time counts: the planned clusters'. */
	u64 cluster_mask;
	/* Waits that found the waiting table full, threads that found no
	 * place of their own, switches on a CPU numbered 64 or above. */
	u64 overflows;
	u64 thread_overflows;
	u64 high_cpu;
	s32 cpu_prio[LAG_CPUS];
	struct waiting waiting[LAG_WAITING];
	struct lag_thread threads[LAG_THREADS];
	struct irq_cpu irq_cpu[LAG_CPUS];
	struct irq_src hard[IRQS];
	struct irq_src threaded[IRQS];
	struct irq_src soft[SOFTIRQS];
	/* ksoftirqd, ktimers. */
	struct irq_src deferred[2];
};

/* src/watch.rs asserts the same numbers. */
_Static_assert(sizeof(struct waiting) == 40, "struct waiting changed");
_Static_assert(sizeof(struct lag_thread) == 72, "struct lag_thread changed");
_Static_assert(sizeof(struct irq_src) == 24, "struct irq_src changed");
_Static_assert(sizeof(struct irq_cpu) == 88, "struct irq_cpu changed");
_Static_assert(sizeof(struct lag) == 40 + 4 * LAG_CPUS + 40 * LAG_WAITING + 72 * LAG_THREADS +
		       88 * LAG_CPUS + 24 * (2 * IRQS + SOFTIRQS + 2),
	       "struct lag changed");

struct {
	__uint(type, BPF_MAP_TYPE_ARRAY);
	__uint(max_entries, 1);
	__uint(map_flags, BPF_F_MMAPABLE);
	__type(key, u32);
	__type(value, struct lag);
} lags SEC(".maps");

static __attribute__((always_inline)) struct lag *lag_on(void)
{
	u32 zero = 0;
	struct lag *l = bpf_map_lookup_elem(&lags, &zero);

	return l && l->on ? l : 0;
}

/* The thread's figures: the first of LAG_THREAD_PROBES places from the one
 * its id hashes to that holds it, else the first free one, claimed with a
 * compare-and-swap since two CPUs may claim at once. */
static __attribute__((always_inline)) struct lag_thread *lag_thread_of(struct lag *l, u32 tid,
								      u32 tgid)
{
	u32 i;

#pragma unroll
	for (i = 0; i < LAG_THREAD_PROBES; i++) {
		struct lag_thread *t = &l->threads[(tid + i) & (LAG_THREADS - 1)];

		if (t->tid == tid && t->tgid == tgid)
			return t;
		if (!t->tid && __sync_val_compare_and_swap(&t->tid, 0, tid) == 0) {
			t->tgid = tgid;
			return t;
		}
	}
	__sync_fetch_and_add(&l->thread_overflows, 1);
	return 0;
}

/* Whether a CPU of `mask` runs work less urgent than `prio`, or nothing. */
static __attribute__((always_inline)) int lag_starved(struct lag *l, u64 mask, s32 prio)
{
	u32 i;
	int starved = 0;

#pragma unroll
	for (i = 0; i < LAG_CPUS; i++)
		if (((mask >> i) & 1) && l->cpu_prio[i] > prio)
			starved = 1;
	return starved;
}

/* A planned real-time thread that may run on several CPUs starts to wait. */
static __attribute__((always_inline)) void lag_ready(struct lag *l, struct task_struct *p,
						     u64 now)
{
	u32 tid = p->pid, tgid = p->tgid, i, placed = 0;
	s32 prio = p->prio;
	struct lag_thread *t;
	u64 mask, starved;

	if (!tid || prio >= FIRST_ORDINARY_PRIO || p->nr_cpus_allowed < 2 || !is_planned(tgid))
		return;
	mask = p->cpus_ptr->bits[0];
	starved = lag_starved(l, mask, prio) ? now : 0;
	t = lag_thread_of(l, tid, tgid);
	if (t) {
		t->waits++;
		if (starved)
			t->starved_at_wake++;
		if (t->mask && t->mask != mask)
			t->mask_changes++;
		t->mask = mask;
	}
#pragma unroll
	for (i = 0; i < LAG_WAITING; i++) {
		struct waiting *w = &l->waiting[i];

		if (placed)
			continue;
		if (w->tid == tid) {
			placed = 1; /* already waiting */
			continue;
		}
		/* A switch on another CPU may read the slot between the swap and
		 * the writes below. Then the thread was switched in at once, so the
		 * wait that is lost had no lag. */
		if (!w->tid && __sync_val_compare_and_swap(&w->tid, 0, tid) == 0) {
			w->tgid = tgid;
			w->prio = prio;
			w->mask = mask;
			w->ready_at = now;
			w->starved_since = starved;
			placed = 1;
		}
	}
	if (!placed) {
		__sync_fetch_and_add(&l->overflows, 1);
		if (t)
			t->overflows++;
	}
}

SEC("tp_btf/sched_wakeup")
int lag_wakeup(u64 *ctx)
{
	struct lag *l = lag_on();

	if (l)
		lag_ready(l, (struct task_struct *)ctx[0], bpf_ktime_get_ns());
	return 0;
}

SEC("tp_btf/sched_wakeup_new")
int lag_wakeup_new(u64 *ctx)
{
	struct lag *l = lag_on();

	if (l)
		lag_ready(l, (struct task_struct *)ctx[0], bpf_ktime_get_ns());
	return 0;
}

/* Add an interval of interrupt time on a cluster CPU to its source and to
 * the CPU's bins. Time in a hard interrupt inside a softirq or an interrupt
 * thread is counted in both, which only makes the figure larger. */
static __attribute__((always_inline)) void irq_add(struct irq_cpu *c, struct irq_src *src,
						   u64 start, u64 end)
{
	u64 d = end - start, bin = end / IRQ_BIN_NS, bin_start = bin * IRQ_BIN_NS, before = 0;

	if (src) {
		src->count++;
		src->sum_ns += d;
		if (d > src->max_ns)
			src->max_ns = d;
	}
	c->total_ns += d;
	if (bin != c->bin) {
		c->prev_ns = bin == c->bin + 1 ? c->bin_ns : 0;
		c->bin_ns = 0;
		c->bin = bin;
	}
	/* The part before this bin began goes to the bin before, up to a whole
	 * bin (a longer interval fills both). */
	if (start < bin_start) {
		before = bin_start - start;
		if (before > IRQ_BIN_NS)
			before = IRQ_BIN_NS;
		c->prev_ns += before;
		if (c->prev_ns > c->busiest_bin_ns)
			c->busiest_bin_ns = c->prev_ns;
		d = end - bin_start;
	}
	c->bin_ns += d;
	if (c->bin_ns > c->busiest_bin_ns)
		c->busiest_bin_ns = c->bin_ns;
	if (c->prev_ns + c->bin_ns > c->busiest_pair_ns)
		c->busiest_pair_ns = c->prev_ns + c->bin_ns;
}

/* The interrupt CPU `id` is, where the clusters count its interrupt time. */
static __attribute__((always_inline)) struct irq_cpu *irq_cpu_of(struct lag *l, u32 id)
{
	if (id >= LAG_CPUS || !((l->cluster_mask >> id) & 1))
		return 0;
	return &l->irq_cpu[id & (LAG_CPUS - 1)];
}

/* An interrupt thread's kind by its name, and for irq/N its irq. */
static __attribute__((always_inline)) u32 irq_thread_kind(struct task_struct *p, u32 *irq)
{
	char n[16];
	u32 i, v = 0, digits = 1;

	__builtin_memcpy(n, p->comm, sizeof(n));
	if (n[0] == 'i' && n[1] == 'r' && n[2] == 'q' && n[3] == '/') {
#pragma unroll
		for (i = 4; i < 8; i++) {
			if (digits && n[i] >= '0' && n[i] <= '9')
				v = v * 10 + (n[i] - '0');
			else
				digits = 0;
		}
		*irq = v;
		return IRQ_THREAD;
	}
	if (n[0] == 'k' && n[1] == 's' && n[2] == 'o' && n[3] == 'f' && n[4] == 't' &&
	    n[5] == 'i' && n[6] == 'r' && n[7] == 'q' && n[8] == 'd' && n[9] == '/')
		return IRQ_KSOFTIRQD;
	if (n[0] == 'k' && n[1] == 't' && n[2] == 'i' && n[3] == 'm' && n[4] == 'e' &&
	    n[5] == 'r' && n[6] == 's' && n[7] == '/')
		return IRQ_KTIMERS;
	return 0;
}

/* Its own section, so `just check-bpf-loops` counts it apart from `watch`:
 * aya reads only the `tp_btf` prefix and is told the tracepoint at load. */
SEC("tp_btf/sched_switch_lag")
int lag_switch(u64 *ctx)
{
	int preempted = (int)ctx[0];
	struct task_struct *prev = (void *)ctx[1];
	struct task_struct *next = (void *)ctx[2];
	struct lag *l = lag_on();
	u32 id = bpf_get_smp_processor_id(), next_tid, i;
	struct irq_cpu *ic;
	s32 next_prio;
	u64 now;

	if (!l)
		return 0;
	if (id >= LAG_CPUS) {
		__sync_fetch_and_add(&l->high_cpu, 1);
		return 0;
	}
	now = bpf_ktime_get_ns();
	next_tid = next->pid;
	next_prio = next_tid ? next->prio : LAG_IDLE_PRIO;
	l->cpu_prio[id & (LAG_CPUS - 1)] = next_prio;

	/* A waiting thread runs: its wait ends. */
	if (next_tid && next_prio < FIRST_ORDINARY_PRIO) {
		u64 since = 0;
		u32 tgid = 0;

#pragma unroll
		for (i = 0; i < LAG_WAITING; i++) {
			struct waiting *w = &l->waiting[i];

			if (w->tid != next_tid)
				continue;
			if (w->starved_since) {
				since = w->starved_since;
				tgid = w->tgid;
			}
			w->starved_since = 0;
			w->tid = 0;
		}
		if (since) {
			u64 d = now - since;
			struct lag_thread *t = lag_thread_of(l, next_tid, tgid);

			if (t) {
				t->starved++;
				t->sum_ns += d;
				if (d > t->max_ns)
					t->max_ns = d;
			}
		}
	}
	/* Taken off while it could still run: it waits again. */
	if (preempted || !prev->__state)
		lag_ready(l, prev, now);
	/* Less urgent work, or nothing, on a CPU of a waiting thread's set. */
#pragma unroll
	for (i = 0; i < LAG_WAITING; i++) {
		struct waiting *w = &l->waiting[i];

		if (w->tid && !w->starved_since && ((w->mask >> id) & 1) && next_prio > w->prio)
			w->starved_since = now;
	}

	/* Interrupt threads on a cluster CPU: their time on it. */
	ic = irq_cpu_of(l, id);
	if (ic) {
		u32 irq = 0, kind;

		if (ic->thread_since) {
			struct irq_src *src = 0;

			if (ic->thread_kind == IRQ_THREAD)
				src = &l->threaded[ic->thread_irq & (IRQS - 1)];
			else if (ic->thread_kind == IRQ_KSOFTIRQD)
				src = &l->deferred[0];
			else if (ic->thread_kind == IRQ_KTIMERS)
				src = &l->deferred[1];
			irq_add(ic, src, ic->thread_since, now);
			ic->thread_since = 0;
		}
		kind = next_tid ? irq_thread_kind(next, &irq) : 0;
		if (kind) {
			ic->thread_since = now;
			ic->thread_kind = kind;
			ic->thread_irq = irq < IRQS ? irq : IRQS - 1;
		}
	}
	return 0;
}

SEC("tp_btf/irq_handler_entry")
int lag_irq_entry(u64 *ctx)
{
	struct lag *l = lag_on();
	struct irq_cpu *ic;

	if (!l || !(ic = irq_cpu_of(l, bpf_get_smp_processor_id())))
		return 0;
	ic->hard_since = bpf_ktime_get_ns();
	ic->hard_irq = (u32)ctx[0];
	return 0;
}

SEC("tp_btf/irq_handler_exit")
int lag_irq_exit(u64 *ctx)
{
	struct lag *l = lag_on();
	struct irq_cpu *ic;

	if (!l || !(ic = irq_cpu_of(l, bpf_get_smp_processor_id())) || !ic->hard_since)
		return 0;
	irq_add(ic, &l->hard[ic->hard_irq & (IRQS - 1)], ic->hard_since, bpf_ktime_get_ns());
	ic->hard_since = 0;
	return 0;
}

SEC("tp_btf/softirq_entry")
int lag_softirq_entry(u64 *ctx)
{
	struct lag *l = lag_on();
	struct irq_cpu *ic;

	if (!l || !(ic = irq_cpu_of(l, bpf_get_smp_processor_id())))
		return 0;
	ic->soft_since = bpf_ktime_get_ns();
	ic->soft_vec = (u32)ctx[0];
	return 0;
}

SEC("tp_btf/softirq_exit")
int lag_softirq_exit(u64 *ctx)
{
	struct lag *l = lag_on();
	struct irq_cpu *ic;

	if (!l || !(ic = irq_cpu_of(l, bpf_get_smp_processor_id())) || !ic->soft_since)
		return 0;
	irq_add(ic, &l->soft[ic->soft_vec & (SOFTIRQS - 1)], ic->soft_since, bpf_ktime_get_ns());
	ic->soft_since = 0;
	return 0;
}

char LICENSE[] SEC("license") = "GPL";
