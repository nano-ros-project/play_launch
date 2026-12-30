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
	if (!c->watched)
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

char LICENSE[] SEC("license") = "GPL";
