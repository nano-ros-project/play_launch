// play_launch #471: does a thread's CPU clock miss time when an urgent thread
// preempts an ORDINARY thread that runs a soft interrupt itself (loopback UDP)?
// All on one CPU: hi (FIFO 40) works 0.7 ms every 2 ms; k (FIFO 30) starts 20 us
// after that and does a fixed 200 us of work; low is always ready.
// usage: inline_softirq <seconds> <udp|spin> <cpu>
#define _GNU_SOURCE
#include <arpa/inet.h>
#include <pthread.h>
#include <sched.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/resource.h>
#include <time.h>
typedef int64_t ns;
static ns rd(clockid_t c){struct timespec t;clock_gettime(c,&t);return t.tv_sec*1000000000LL+t.tv_nsec;}
#define now() rd(CLOCK_MONOTONIC)
static void until(ns at){struct timespec t={at/1000000000LL,at%1000000000LL};while(clock_nanosleep(CLOCK_MONOTONIC,TIMER_ABSTIME,&t,0));}
static void spin(long n){unsigned long x=88172645463325252UL;for(long i=0;i<n;i++){x^=x<<13;x^=x>>7;x^=x<<17;}__asm__ volatile(""::"r"(x));}
static double per_ns;static int cpu,udp;static volatile int stop;static ns t0,P=2000000;static long N;static unsigned long sent;
static void rt(int prio){cpu_set_t s;CPU_ZERO(&s);CPU_SET(cpu,&s);struct sched_param p={prio};if(sched_setaffinity(0,sizeof s,&s)||(prio&&sched_setscheduler(0,SCHED_FIFO,&p))){perror("sched");exit(1);}}
static void*hi(void*a){rt(40);for(long i=0;i<N;i++){until(t0+i*P);spin(700000*per_ns);}return a;}
static void*low(void*a){rt(0);int r=socket(AF_INET,SOCK_DGRAM,0),s=socket(AF_INET,SOCK_DGRAM,0);struct sockaddr_in d={.sin_family=AF_INET,.sin_addr.s_addr=htonl(INADDR_LOOPBACK)};socklen_t l=sizeof d;bind(r,(void*)&d,l);getsockname(r,(void*)&d,&l);char b[1024]={0};
 while(!stop){if(udp){sendto(s,b,sizeof b,0,(void*)&d,l);recv(r,b,sizeof b,MSG_DONTWAIT);sent++;}else spin(1000);}return a;}
int main(int c,char**v){(void)c;N=atol(v[1])*1000000000LL/P;udp=!strcmp(v[2],"udp");cpu=atoi(v[3]);
 rt(0);ns best=1LL<<60;for(int i=0;i<200;i++){ns a=now();spin(500000);ns d=now()-a;if(d<best)best=d;}per_ns=500000.0/best;
 pthread_t h,l;t0=now()+100000000;pthread_create(&l,0,low,0);pthread_create(&h,0,hi,0);rt(30);
 long jobs=0,sw=0,over30=0,over100=0;ns worst=0;
 for(long i=0;i<N;i++){until(t0+i*P+720000);struct rusage a,b;getrusage(RUSAGE_THREAD,&a);ns w=now(),u=rd(CLOCK_THREAD_CPUTIME_ID);spin(200000*per_ns);ns g=(now()-w)-(rd(CLOCK_THREAD_CPUTIME_ID)-u);getrusage(RUSAGE_THREAD,&b);
  jobs++;if(a.ru_nvcsw!=b.ru_nvcsw||a.ru_nivcsw!=b.ru_nivcsw){sw++;continue;}if(g>30000)over30++;if(g>100000)over100++;if(g>worst)worst=g;}
 stop=1;pthread_join(h,0);pthread_join(l,0);
 printf("%s: %ld jobs, %ld with a switch; clock behind the wall by over 30 us in %ld, over 100 us in %ld, at most %.1f us; %lu messages sent\n",v[2],jobs,sw,over30,over100,worst/1e3,sent);}
