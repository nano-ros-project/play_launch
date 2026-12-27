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
#define RING 65536
typedef int64_t ns;
static ns now(void){struct timespec t;clock_gettime(CLOCK_MONOTONIC,&t);return t.tv_sec*1000000000LL+t.tv_nsec;}
static void until(ns at){struct timespec t={at/1000000000LL,at%1000000000LL};while(clock_nanosleep(CLOCK_MONOTONIC,TIMER_ABSTIME,&t,0));}
static cpu_set_t set; static int cpus[16],m,sections,lowfifo; static char kind; static void*page;
static ns t0; static long cycles; static const ns PERIOD=5000000;
struct rec{ns start,end;int cpu,cpu_before;};
static struct rec *hi[16],*kr;
struct sec{ns b,e;int cpu;};
static struct sec *ring[16]; static atomic_long*pos; static atomic_int*stopp;
#define stop (*stopp)
static void rt(int prio){struct sched_param p={prio};if(sched_setaffinity(0,sizeof set,&set)||(prio?sched_setscheduler(0,SCHED_FIFO,&p):0)){perror("sched");exit(1);}}
static void burn(ns d){struct timespec a,b;clock_gettime(CLOCK_THREAD_CPUTIME_ID,&a);do clock_gettime(CLOCK_THREAD_CPUTIME_ID,&b);while((b.tv_sec-a.tv_sec)*1000000000LL+b.tv_nsec-a.tv_nsec<d);}
static void*hif(void*a){long i=(long)a;rt(40+i);for(long c=0;c<cycles;c++){until(t0+c*PERIOD+1000000);hi[i][c].start=now();burn(1000000+(i!=c%m?1000000:0)+(c%50)*1000);hi[i][c].end=now();hi[i][c].cpu=sched_getcpu();}return 0;}
static void*kf(void*a){rt(30);for(long c=0;c<cycles;c++){kr[c].cpu_before=sched_getcpu();until(t0+c*PERIOD+1300000);kr[c].start=now();kr[c].cpu=sched_getcpu();burn(200000);kr[c].end=now();}return 0;}
static void low_call(long i){static int fx;switch(kind){case 's':syscall(SYS_membarrier,MEMBARRIER_CMD_PRIVATE_EXPEDITED,0,0);break;
 case '1':if(i==0)syscall(SYS_membarrier,MEMBARRIER_CMD_PRIVATE_EXPEDITED,0,0);else syscall(SYS_getppid);break;
 case 'g':syscall(SYS_getppid);break;case 'y':sched_yield();break;
 case 'm':mprotect(page,4096,PROT_READ);mprotect(page,4096,PROT_READ|PROT_WRITE);break;
 case 'f':syscall(SYS_futex,&fx,FUTEX_WAKE_PRIVATE,1,0,0,0);break;case 'p':{struct timespec z={0,1000};nanosleep(&z,0);break;}}}
static void*lowf(void*a){long i=(long)a;rt(lowfifo?10:0);while(!stop){ns n=now();ns in=(n-t0)%PERIOD;if(n<t0||in>4000000){until(n<t0?t0:n-in+PERIOD);continue;}
  if(sections){long p=pos[i];struct sec*s=&ring[i][p%RING];s->b=now();s->cpu=sched_getcpu();low_call(i);s->e=now();pos[i]=p+1;}
  else for(volatile int j=0;j<100;j++);}return 0;}
static void*target(void*a){cpu_set_t s;CPU_ZERO(&s);CPU_SET((long)a,&s);sched_setaffinity(0,sizeof s,&s);while(!stop)for(volatile int j=0;j<1000;j++);return 0;}
static void*shm(size_t n){return mmap(0,n,3,MAP_SHARED|MAP_ANONYMOUS,-1,0);}
static long calls(int cpu,ns a,ns b){long n=0;for(int i=0;i<m;i++)for(long p=pos[i],j=p>RING?p-RING:0;j<p;j++){struct sec s=ring[i][j%RING];if(s.cpu==cpu&&s.b>=a&&s.b<b)n++;}return n;}
static int cmp(const void*a,const void*b){ns x=*(ns*)a,y=*(ns*)b;return x<y?-1:x>y;}
int main(int c,char**v){cycles=atol(v[1]);sections=strcmp(v[2],"none")!=0;kind=v[2][0];page=mmap(0,4096,3,MAP_PRIVATE|MAP_ANONYMOUS,-1,0);lowfifo=!strcmp(v[3],"fifo");int targets=atoi(v[4]);CPU_ZERO(&set);for(char*s=strtok(v[5],",");s;s=strtok(0,",")){cpus[m]=atoi(s);CPU_SET(cpus[m++],&set);}
 syscall(SYS_membarrier,MEMBARRIER_CMD_REGISTER_PRIVATE_EXPEDITED,0,0);
 int apart=strchr(v[2],'+')!=0;pos=shm(16*sizeof*pos);stopp=shm(sizeof*stopp);if(getenv("LOCK")&&mlockall(MCL_CURRENT|MCL_FUTURE))perror("mlockall");kr=calloc(cycles,sizeof*kr);pthread_t t[64];int n=0;memset(kr,1,cycles*sizeof*kr);
 for(long i=0;i<m;i++){hi[i]=calloc(cycles,sizeof**hi);memset(hi[i],1,cycles*sizeof**hi);ring[i]=shm(RING*sizeof**ring);memset(ring[i],0,RING*sizeof**ring);}
 t0=now()+200000000;for(long i=0;i<targets;i++)pthread_create(&t[n++],0,target,(void*)(long)(12+i));
 for(long i=0;i<m;i++){if(!apart)pthread_create(&t[n++],0,lowf,(void*)i);else if(!fork()){syscall(SYS_membarrier,MEMBARRIER_CMD_REGISTER_PRIVATE_EXPEDITED,0,0);pthread_t q;pthread_create(&q,0,lowf,(void*)i);pthread_join(q,0);_exit(0);}}
 // every cycle's sections are looked up by a thread of the main program's own
 pthread_t h[32];int hn=0;for(long i=0;i<m;i++)pthread_create(&h[hn++],0,hif,(void*)i);pthread_create(&h[hn++],0,kf,0);
 ns*d=calloc(cycles,sizeof*d),*len=calloc(cycles,sizeof*len);long dn=0,fresh=0,same=0,lost=0;ns*fd=calloc(cycles,sizeof*fd);
 for(long q=0;q<cycles;q++){until(t0+q*PERIOD+4200000);int f=q%m;ns first=hi[f][q].end;ns k=kr[q].start;if(k<first)continue;/* another ended before */
  if(k-first>100000)printf("   cycle %ld: k waited %.1f us, on CPU %d before, ran on %d; the first ended on CPU %d, the other %.1f us later on %d; less urgent calls on the free CPU meanwhile: %ld\n",q,(k-first)/1e3,kr[q].cpu_before,kr[q].cpu,hi[f][q].cpu,(hi[(f+1)%m][q].end-first)/1e3,hi[(f+1)%m][q].cpu,calls(hi[f][q].cpu,first,kr[q].start)),lost++;
  d[dn++]=k-first;if(kr[q].cpu_before==hi[f][q].cpu)same++;
  for(long i=0;i<m;i++){long p=pos[i];for(long j=p>RING?p-RING:0;j<p;j++){struct sec s=ring[i][j%RING];if(s.b<t0+q*PERIOD)continue;
    if(s.b>=first&&s.b<k&&s.cpu==kr[q].cpu&&k-first>1000){fd[fresh]=k-first;len[fresh++]=s.e-s.b;goto next;}}}
  next:;}
 for(long i=0;i<m;i++)for(long j=0;j<RING;j++){ns l=ring[i][j].e-ring[i][j].b;(void)l;}
 for(int i=0;i<hn;i++)pthread_join(h[i],0);stop=1;for(int i=0;i<n;i++)pthread_join(t[i],0);
 qsort(d,dn,sizeof*d,cmp);printf("%s low=%s targets=%d m=%d: %ld waits after the first more urgent job ended: median %.1f us, p99 %.1f, max %.1f; %ld over 100 us\n",v[2],v[3],targets,m,dn,d[dn/2]/1e3,d[dn*99/100]/1e3,d[dn-1]/1e3,lost);(void)same;
 if(fresh){qsort(fd,fresh,sizeof*fd,cmp);printf("   a less urgent thread began a section on that CPU after it was freed in %ld (%.1f%%): wait median %.1f us, max %.1f\n",fresh,100.0*fresh/dn,fd[fresh/2]/1e3,fd[fresh-1]/1e3);}
 ns*al=calloc(m*RING,sizeof*al);long an=0;for(long i=0;i<m;i++)for(long j=0;j<RING;j++)if(ring[i][j].e)al[an++]=ring[i][j].e-ring[i][j].b;if(an){qsort(al,an,sizeof*al,cmp);printf("   one section call: median %.1f us, p99 %.1f\n",al[an/2]/1e3,al[an*99/100]/1e3);}
 return 0;}
