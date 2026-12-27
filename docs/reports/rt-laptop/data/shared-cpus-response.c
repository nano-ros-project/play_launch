// NOTE, 2026-12-28: burn() ends by the thread's CPU clock, which can miss time (#471). Use shared-cpus-work.c.
// What a waiting SCHED_FIFO thread waits for when another CPU of its set frees
// (play_launch #407). Threads may run on the CPUs of `set`:
//   hi[m]  most urgent, released together, one per CPU; hi[0] ends first, each in turn
//   k      released while they run
//   low[m] least urgent, always ready; each repeats a section that cannot be
//          preempted: membarrier(PRIVATE_EXPEDITED), which waits for an IPI to
//          every CPU that runs a thread of the process, with preemption off.
// With eager preemption k starts when hi[0] ends.
// usage: pull <cycles> <mode: none|section> <low: fifo|other> <targets> <cpu,cpu,..>
#define _GNU_SOURCE
#include <linux/membarrier.h>
#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>
#include <sys/mman.h>
#include <linux/futex.h>
#include <sys/resource.h>
#define RING 65536
typedef int64_t ns;
static ns now(void){struct timespec t;clock_gettime(CLOCK_MONOTONIC,&t);return t.tv_sec*1000000000LL+t.tv_nsec;}
static void until(ns at){struct timespec t={at/1000000000LL,at%1000000000LL};while(clock_nanosleep(CLOCK_MONOTONIC,TIMER_ABSTIME,&t,0));}
static cpu_set_t set; static int cpus[16],m,sections,lowfifo; static char kind; static void*page;
static ns t0; static long cycles; static const ns PERIOD=5000000; static int fixed; static ns KOFF=300000; static _Atomic ns cost[17]; static atomic_int kcpu;
static ns cpu_ns(void){struct timespec a;clock_gettime(CLOCK_THREAD_CPUTIME_ID,&a);return a.tv_sec*1000000000LL+a.tv_nsec;}
static void top(int i,ns v){if(v>cost[i])cost[i]=v;}
struct rec{ns start,end;int cpu,cpu_before,cpu_end;long vol,inv,flt;};
static int pin;static void pinto(int cpu){if(!pin)return;cpu_set_t s;CPU_ZERO(&s);CPU_SET(cpu,&s);if(sched_setaffinity(0,sizeof s,&s)){perror("pin");exit(1);}}
static struct rec *hi[16],*kr;
struct sec{ns b,e;int cpu;};
static struct sec *ring[16]; static atomic_long*pos; static atomic_int*stopp;
#define stop (*stopp)
static void rt(int prio){struct sched_param p={prio};if(sched_setaffinity(0,sizeof set,&set)||(prio?sched_setscheduler(0,SCHED_FIFO,&p):0)){perror("sched");exit(1);}}
static void burn(ns d){struct timespec a,b;clock_gettime(CLOCK_THREAD_CPUTIME_ID,&a);do clock_gettime(CLOCK_THREAD_CPUTIME_ID,&b);while((b.tv_sec-a.tv_sec)*1000000000LL+b.tv_nsec-a.tv_nsec<d);}
static void*hif(void*a){long i=(long)a;rt(40+i);pinto(cpus[i]);for(long c=0;c<cycles;c++){until(t0+c*PERIOD+1000000);ns u=cpu_ns();hi[i][c].start=now();burn(fixed?(i?2000000:1000000):1000000+(i!=c%m?1000000:0)+(c%50)*1000);hi[i][c].end=now();hi[i][c].cpu=sched_getcpu();
  if(fixed&&i&&!pin){cpu_set_t s;CPU_ZERO(&s);CPU_SET(kcpu,&s);sched_setaffinity(0,sizeof s,&s);sched_setaffinity(0,sizeof set,&set);}if(c)top(i,cpu_ns()-u);}return 0;}
static void*kf(void*a){rt(30);pinto(cpus[0]);for(long c=0;c<cycles;c++){kr[c].cpu_before=sched_getcpu();until(t0+c*PERIOD+1000000+KOFF);ns u=cpu_ns();kr[c].start=now();kr[c].cpu=sched_getcpu();struct rusage a,b;getrusage(RUSAGE_THREAD,&a);burn(200000);kcpu=sched_getcpu();kr[c].end=now();kr[c].cpu_end=kcpu;getrusage(RUSAGE_THREAD,&b);kr[c].vol=b.ru_nvcsw-a.ru_nvcsw;kr[c].inv=b.ru_nivcsw-a.ru_nivcsw;kr[c].flt=b.ru_minflt-a.ru_minflt+b.ru_majflt-a.ru_majflt;if(c)top(16,cpu_ns()-u);}return 0;}
static void low_call(long i){static int fx;switch(kind){case 's':syscall(SYS_membarrier,MEMBARRIER_CMD_PRIVATE_EXPEDITED,0,0);break;
 case '1':if(i==0)syscall(SYS_membarrier,MEMBARRIER_CMD_PRIVATE_EXPEDITED,0,0);else syscall(SYS_getppid);break;
 case 'g':syscall(SYS_getppid);break;case 'y':sched_yield();break;
 case 'm':mprotect(page,4096,PROT_READ);mprotect(page,4096,PROT_READ|PROT_WRITE);break;
 case 'f':syscall(SYS_futex,&fx,FUTEX_WAKE_PRIVATE,1,0,0,0);break;case 'p':{struct timespec z={0,1000};nanosleep(&z,0);break;}}}
static void*lowf(void*a){long i=(long)a;rt(lowfifo?10:0);if(!getenv("LOWFREE"))pinto(cpus[i]);while(!stop){ns n=now();ns in=(n-t0)%PERIOD;if(n<t0||in>4000000){until(n<t0?t0:n-in+PERIOD);continue;}
  if(sections){long p=pos[i];struct sec*s=&ring[i][p%RING];s->b=now();s->cpu=sched_getcpu();low_call(i);s->e=now();pos[i]=p+1;}
  else for(volatile int j=0;j<100;j++);}return 0;}
static void*target(void*a){cpu_set_t s;CPU_ZERO(&s);CPU_SET((long)a,&s);sched_setaffinity(0,sizeof s,&s);while(!stop)for(volatile int j=0;j<1000;j++);return 0;}
static void*shm(size_t n){return mmap(0,n,3,MAP_SHARED|MAP_ANONYMOUS,-1,0);}
static long calls(int cpu,ns a,ns b){long n=0;for(int i=0;i<m;i++)for(long p=pos[i],j=p>RING?p-RING:0;j<p;j++){struct sec s=ring[i][j%RING];if(s.cpu==cpu&&s.b>=a&&s.b<b)n++;}return n;}
static int cmp(const void*a,const void*b){ns x=*(ns*)a,y=*(ns*)b;return x<y?-1:x>y;}
// every line of /proc/interrupts for the first two CPUs, once a cycle
#define ROWS 400
static char name[ROWS][24]; static int rows; static unsigned (*iq)[ROWS][2];
static void irqs(long q){static char b[1<<20];FILE*f=fopen("/proc/interrupts","r");int k=0,col[2]={-1,-1};if(!fgets(b,sizeof b,f))exit(3);{char*s=b,*e;int c=0;while((e=strstr(s,"CPU"))){int n=strtol(e+3,&s,10);for(int i=0;i<2;i++)if(n==cpus[i])col[i]=c;c++;}if(col[0]<0||col[1]<0)exit(4);}
 while(k<ROWS&&fgets(b,sizeof b,f)){char*p=b;while(*p==' ')p++;char*e=strchr(p,':');if(!e)continue;*e=0;if(!name[k][0])snprintf(name[k],24,"%s",p);p=e+1;for(int c=0;c<=col[1];c++){char*s=p;long x=strtol(p,&p,10);if(s==p)break;if(c==col[0])iq[q][k][0]=x;if(c==col[1])iq[q][k][1]=x;}k++;}rows=k;fclose(f);}
static void show(long q){for(int c=0;c<2;c++){printf("      interrupts on CPU %d in this cycle:",cpus[c]);for(int k=0;k<rows;k++){unsigned d=iq[q][k][c]-iq[q-1][k][c];if(d)printf(" %s %u",name[k],d);}puts("");}}
int main(int c,char**v){fixed=getenv("FIXED")!=0;pin=getenv("PIN")!=0;if(fixed)KOFF=100000;cycles=atol(v[1]);sections=strcmp(v[2],"none")!=0;kind=v[2][0];page=mmap(0,4096,3,MAP_PRIVATE|MAP_ANONYMOUS,-1,0);lowfifo=!strcmp(v[3],"fifo");int targets=atoi(v[4]);CPU_ZERO(&set);for(char*s=strtok(v[5],",");s;s=strtok(0,",")){cpus[m]=atoi(s);CPU_SET(cpus[m++],&set);}
 syscall(SYS_membarrier,MEMBARRIER_CMD_REGISTER_PRIVATE_EXPEDITED,0,0);
 int apart=strchr(v[2],'+')!=0;pos=shm(16*sizeof*pos);stopp=shm(sizeof*stopp);if(getenv("LOCK")&&mlockall(MCL_CURRENT|MCL_FUTURE))perror("mlockall");kr=calloc(cycles,sizeof*kr);pthread_t t[64];int n=0;memset(kr,1,cycles*sizeof*kr);
 for(long i=0;i<m;i++){hi[i]=calloc(cycles,sizeof**hi);memset(hi[i],1,cycles*sizeof**hi);ring[i]=shm(RING*sizeof**ring);memset(ring[i],0,RING*sizeof**ring);}
 t0=now()+200000000;for(long i=0;i<targets;i++)pthread_create(&t[n++],0,target,(void*)(long)(12+i));
 for(long i=0;i<m;i++){if(!apart)pthread_create(&t[n++],0,lowf,(void*)i);else if(!fork()){syscall(SYS_membarrier,MEMBARRIER_CMD_REGISTER_PRIVATE_EXPEDITED,0,0);pthread_t q;pthread_create(&q,0,lowf,(void*)i);pthread_join(q,0);_exit(0);}}
 // every cycle's sections are looked up by a thread of the main program's own
 pthread_t h[32];int hn=0;for(long i=0;i<m;i++)pthread_create(&h[hn++],0,hif,(void*)i);pthread_create(&h[hn++],0,kf,0);
 iq=calloc(cycles+1,sizeof*iq);memset(iq,0,cycles*sizeof*iq);for(long q=0;q<cycles;q++){until(t0+q*PERIOD+4200000);irqs(q);}
 for(int i=0;i<hn;i++)pthread_join(h[i],0);stop=1;for(int i=0;i<n;i++)pthread_join(t[i],0);
 long w=0,stuck=0,over=0;ns bound=getenv("BOUND_US")?atoll(getenv("BOUND_US"))*1000:0;ns*r=calloc(cycles,sizeof*r);
 for(long q=1;q<cycles;q++){r[w]=kr[q].end-(t0+q*PERIOD+1000000+KOFF);if(bound&&r[w]>bound){over++;ns z=t0+q*PERIOD+1000000;printf("   job %ld (us after the urgent release): hi0 %.0f to %.0f on %d, hi1 %.0f to %.0f on %d, k released %.0f, on %d before, ran %.0f to %.0f on %d, then %d; gave up the CPU by itself %ld, preempted %ld, page faults %ld\n",q,(hi[0][q].start-z)/1e3,(hi[0][q].end-z)/1e3,hi[0][q].cpu,(hi[1][q].start-z)/1e3,(hi[1][q].end-z)/1e3,hi[1][q].cpu,KOFF/1e3,kr[q].cpu_before,(kr[q].start-z)/1e3,(kr[q].end-z)/1e3,kr[q].cpu,kr[q].cpu_end,kr[q].vol,kr[q].inv,kr[q].flt);show(q);}w++;int f=hi[0][q].end<hi[1][q].end?0:1;if(kr[q].start-hi[f][q].end>100000)stuck++;}
 for(int c=0;c<2;c++){printf("   all cycles, CPU %d, median/p99/max a cycle:",cpus[c]);for(int k=0;k<rows;k++){static ns x[200000];long u=0,s=0;for(long q=1;q<cycles;q++){x[u]=(unsigned)(iq[q][k][c]-iq[q-1][k][c]);s+=x[u++];}if(!s)continue;qsort(x,u,sizeof*x,cmp);printf(" %s %ld/%ld/%ld",name[k],(long)x[u/2],(long)x[u*99/100],(long)x[u-1]);}puts("");}
 qsort(r,w,sizeof*r,cmp);
 printf("%s %s: %ld jobs of k: response median %.1f us, p99 %.1f, p99.9 %.1f, max %.1f; k started over 100 us after the first end in %ld; over the bound of %ld us: %ld\n   most CPU time of one job: hi0 %.1f us, hi1 %.1f, k %.1f\n",pin?"pinned":fixed?"fixed":"swapped",v[2],w,r[w/2]/1e3,r[w*99/100]/1e3,r[w*999/1000]/1e3,r[w-1]/1e3,stuck,(long)(bound/1000),over,cost[0]/1e3,cost[1]/1e3,cost[16]/1e3);
 return 0;}
