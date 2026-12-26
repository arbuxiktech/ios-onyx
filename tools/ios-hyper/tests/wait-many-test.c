/* vk_sync_timeline.c's wait for any of several timelines, on the PC: a "GPU" that is a clock. See mesa-85fda3b-popsicle.patch */
#include "vk_sync_timeline.h"
#include "vk_device.h"
#include "vk_physical_device.h"
#include "util/os_time.h"
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <unistd.h>
#include <pthread.h>
struct fake { struct vk_sync vk; uint64_t done_at; bool lost; };
static unsigned polls;
static VkResult f_init(struct vk_device *d, struct vk_sync *s, uint64_t v){struct fake*f=(void*)s;f->done_at=v?0:UINT64_MAX;f->lost=false;return VK_SUCCESS;}
static void f_finish(struct vk_device *d, struct vk_sync *s){}
static VkResult f_reset(struct vk_device *d, struct vk_sync *s){return f_init(d,s,0);}
static VkResult f_wait(struct vk_device *d, struct vk_sync *s, uint64_t v, enum vk_sync_wait_flags fl, uint64_t abs){
   struct fake*f=(void*)s; __atomic_fetch_add(&polls,1,__ATOMIC_RELAXED);
   if (f->lost) return VK_ERROR_DEVICE_LOST;
   uint64_t now=os_time_get_nano(), until=f->done_at<abs?f->done_at:abs;
   if (until>now) usleep((until-now)/1000+1);
   return os_time_get_nano()>=f->done_at?VK_SUCCESS:VK_TIMEOUT;}
static const struct vk_sync_type fake_type={.size=sizeof(struct fake),.features=VK_SYNC_FEATURE_BINARY|VK_SYNC_FEATURE_GPU_WAIT|VK_SYNC_FEATURE_CPU_WAIT|VK_SYNC_FEATURE_CPU_RESET|VK_SYNC_FEATURE_GPU_MULTI_WAIT|VK_SYNC_FEATURE_WAIT_ANY|VK_SYNC_FEATURE_WAIT_PENDING,.init=f_init,.finish=f_finish,.reset=f_reset,.wait=f_wait};
static struct vk_sync_timeline_type T; static struct vk_device *dev; static int bad;
static void *za(void*u,size_t s,size_t a,VkSystemAllocationScope c){return malloc(s);} static void zf(void*u,void*p){free(p);} static void *zr(void*u,void*p,size_t s,size_t a,VkSystemAllocationScope c){return realloc(p,s);}
static struct vk_sync *mk(void){struct vk_sync*s=calloc(1,sizeof(struct vk_sync_timeline));s->type=&T.sync;if(T.sync.init(dev,s,0))abort();s->type=&T.sync;return s;}
static void gpu(struct vk_sync*s,uint64_t v,uint64_t in_us,bool lost){struct vk_sync_timeline_point*p;if(vk_sync_timeline_alloc_point(dev,vk_sync_as_timeline(s),v,&p))abort();struct fake*f=(void*)&p->sync;f->done_at=os_time_get_nano()+in_us*1000;f->lost=lost;vk_sync_timeline_point_install(dev,p);}
struct late{struct vk_sync*s;uint64_t v;unsigned us;int kind;};
static void *late_fn(void*a){struct late*l=a;usleep(l->us);if(l->kind)gpu(l->s,l->v,20000,false);else T.sync.signal(dev,l->s,l->v);return NULL;}
static double cpu(void){struct timespec t;clock_gettime(CLOCK_PROCESS_CPUTIME_ID,&t);return t.tv_sec*1e3+t.tv_nsec/1e6;}
static void run(const char*n,struct vk_sync*a,uint64_t va,struct vk_sync*b,uint64_t vb,enum vk_sync_wait_flags fl,uint64_t tmo_us,VkResult want,double lo,double hi){
   struct vk_sync_wait w[2]={{.sync=a,.wait_value=va},{.sync=b,.wait_value=vb}}; polls=0; double c=cpu(); uint64_t t=os_time_get_nano();
   VkResult r=T.sync.wait_many(dev,2,w,fl,tmo_us==UINT64_MAX?UINT64_MAX:t+tmo_us*1000); double ms=(os_time_get_nano()-t)/1e6; c=cpu()-c;
   bool ok=r==want&&ms>=lo&&ms<=hi&&c<5; bad+=!ok; printf("%-4s %-34s result %d in %.2f ms, cpu %.2f ms, %u asks\n",ok?"ok":"BAD",n,r,ms,c,polls);}
int main(void){
   dev=calloc(1,sizeof(*dev)); dev->alloc=(VkAllocationCallbacks){.pfnAllocation=za,.pfnReallocation=zr,.pfnFree=zf};
   dev->physical=calloc(1,sizeof(struct vk_physical_device));
   T=vk_sync_timeline_get_type(&fake_type); enum vk_sync_wait_flags ANY=VK_SYNC_WAIT_ANY; pthread_t th;
   struct vk_sync*g=mk(),*h=mk();
   run("nothing comes: timeout",g,1,h,1,ANY,50000,VK_TIMEOUT,49,60);
   run("value 0 is there already",g,0,h,1,ANY,UINT64_MAX,VK_SUCCESS,0,1);
   { /* before: vk_sync.c __vk_sync_wait_many's loop */
      struct vk_sync*o=mk(); gpu(o,1,100000,false); polls=0; double c=cpu(); struct vk_sync*w[2]={o,h}; bool d=false;
      while(!d) for(int i=0;i<2&&!d;i++) d=T.sync.wait(dev,w[i],1,0,0)==VK_SUCCESS;
      printf("     (the loop before, 100 ms of GPU work: cpu %.2f ms, %u asks)\n",cpu()-c,polls); }
   gpu(g,1,100000,false); run("the GPU is done first",g,1,h,1,ANY,UINT64_MAX,VK_SUCCESS,95,106);
   run("signaled already",g,1,h,1,ANY,UINT64_MAX,VK_SUCCESS,0,1);
   gpu(g,2,300000,false); struct late l={h,1,50000,0}; pthread_create(&th,0,late_fn,&l);
   run("the host wakes during GPU work",g,2,h,1,ANY,UINT64_MAX,VK_SUCCESS,48,56); pthread_join(th,0);
   gpu(g,3,310000,false); run("two submissions, the second",g,3,h,2,ANY,UINT64_MAX,VK_SUCCESS,290,320);
   l=(struct late){h,2,40000,0}; pthread_create(&th,0,late_fn,&l);
   run("the host wakes, GPU idle",g,4,h,2,ANY,UINT64_MAX,VK_SUCCESS,38,44); pthread_join(th,0);
   l=(struct late){g,4,40000,1}; pthread_create(&th,0,late_fn,&l);
   run("submitted later, then done",g,4,h,3,ANY,UINT64_MAX,VK_SUCCESS,58,68); pthread_join(th,0);
   gpu(h,3,30000,false); run("the second timeline's GPU work",g,5,h,3,ANY,UINT64_MAX,VK_SUCCESS,28,36);
   gpu(g,5,30000,false); gpu(h,4,60000,false); run("all of them",g,5,h,4,0,UINT64_MAX,VK_SUCCESS,55,66);
   gpu(g,6,80000,false); run("GPU work, timeout before",g,6,h,5,ANY,20000,VK_TIMEOUT,19,24);
   run("pending is enough",g,6,h,5,ANY|VK_SYNC_WAIT_PENDING,UINT64_MAX,VK_SUCCESS,0,1);
   run("... and it ends",g,6,h,5,ANY,UINT64_MAX,VK_SUCCESS,40,66);
   gpu(g,7,50000,true); run("the device is lost",g,7,h,5,ANY,UINT64_MAX,VK_ERROR_DEVICE_LOST,0,5);
   printf(bad?"FAILED: %d\n":"all ok\n",bad); return bad!=0;}
