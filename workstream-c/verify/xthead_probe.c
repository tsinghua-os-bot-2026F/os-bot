/* Only uses memory, scheduling and signals. No peripheral accesses. */
#include <pthread.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>

typedef unsigned char byte;
extern int check_live_vector(byte *, byte *, unsigned, int);
extern void akars_i422_rgb(byte *, byte *, byte *, byte *, byte *, byte *, size_t);
#define CHECK(cond) do { if (!(cond)) { printf("FAIL line %d\n", __LINE__); return 1; } } while (0)
static volatile sig_atomic_t handled;
static void handler(int signo) {
    __asm__ volatile ("th.vsetvli t0,zero,e8,m8,d1\n"
                      "th.vmv.v.i v0,0\nth.vmv.v.i v8,0\n"
                      "th.vmv.v.i v16,0\nth.vmv.v.i v24,0" ::: "t0","memory");
    handled = signo;
}
static int registers(unsigned tag, int pid) {
    byte src[512] __attribute__((aligned(16))), dst[512] __attribute__((aligned(16)));
    for (int i=0; i<512; ++i) src[i] = (i * 67 + i / 128 + tag * 17) & 255;
    CHECK(!check_live_vector(src,dst,tag,pid));
    for (int i=0; i<512; ++i) CHECK(src[i]==dst[i]);
    return 0;
}
static void *worker(void *arg) {
    for (unsigned i=0; i<256; i++)
        if (registers(4*i+(uintptr_t)arg,0)) return (void *)1;
    return NULL;
}
static int memory(void) {
    byte a[1024], b[1024];
    for (int n=0; n<=256; ++n) {
        for(int i=0;i<1024;i++) a[i]=b[i]=(i*79+n);
        CHECK(memset(a+5,0x1ee,n)==a+5);
        for(int i=0;i<1024;i++) CHECK(a[i]==((i>=5 && i<5+n)?238:b[i]));
        CHECK(memcpy(a+5,b+5,n)==a+5 && !memcmp(a,b,1024));
        if (n) {
            a[n-1]=255; b[n-1]=2;
            CHECK(memcmp(a,b,n)==253 && memcmp(b,a,n)==-253);
        }
        for(int shift=1;shift<=67;shift+=11) {
            for(int dir=0;dir<2;dir++) {
                for(int i=0;i<512;i++) a[i]=b[i]=(i*79+n);
                int from=dir?shift:0, to=dir?0:shift;
                CHECK(memmove(a+to,a+from,n)==a+to);
                for(int i=0;i<512;i++)
                    CHECK(a[i]==b[(i>=to && i<to+n)?from+i-to:i]);
            }
        }
    }
    byte *p=mmap(NULL,8192,PROT_READ|PROT_WRITE,MAP_ANONYMOUS|MAP_PRIVATE,-1,0);
    CHECK(p!=MAP_FAILED && !mprotect(p+4096,4096,PROT_NONE));
    for(int n=0;n<196;n++) {
        char *s=(char*)p+4095-n, *t=(char*)a+n%61;
        memset(s,0xf3,n); s[n]=0; memcpy(t,s,n+1);
        CHECK(strlen(s)==(size_t)n && !strcmp(s,t) && !strcmp(t,s));
        t[n]=1; CHECK(strcmp(s,t)==-1 && strcmp(t,s)==1);
        if(n) {
            t[n/2]=7;
            CHECK(strcmp(t,s)==-236 && strcmp(s,t)==236);
        }
    }
    munmap(p,8192);
    return 0;
}
static int clip(int x) { return x<0?0:x>255?255:x; }
static int rgb(void) {
    static byte y[131072],u[65536],v[65536],out[393218];
    for(int i=0;i<65536;i++) {
        y[2*i]=127*i; y[2*i+1]=71*i+255; u[i]=i; v[i]=i>>8;
    }
    int sizes[]={1,3,15,16,17,31,32,33,319,320,321,65536};
    for(unsigned k=0;k<sizeof(sizes)/sizeof(*sizes);k++) {
        int n=sizes[k];
        byte *r=out+1,*g=r+2*n,*b=g+2*n;
        out[0]=out[6*n+1]=85;
        akars_i422_rgb(y,u,v,r,g,b,n);
        CHECK(out[0]==85 && out[6*n+1]==85);
        for(int j=0;j<2*n;j++) {
            int x=u[j/2]-128,z=v[j/2]-128;
            CHECK(r[j]==clip(y[j]+((91881*z)>>16)));
            CHECK(g[j]==clip(y[j]-((22554*x+46802*z)>>16)));
            CHECK(b[j]==clip(y[j]+((116130*x)>>16)));
        }
    }
    return 0;
}
int main(void) {
    setbuf(stdout,NULL);
    CHECK(!memory()); puts("vector memory + guard pages OK");
    CHECK(!rgb()); puts("I422 65536 UV combinations + tails OK");
    pthread_t t[4];
    for(uintptr_t i=0;i<4;i++) CHECK(!pthread_create(&t[i],NULL,worker,(void *)i));
    for(int i=0;i<4;i++) { void *ret; CHECK(!pthread_join(t[i],&ret) && !ret); }
    puts("4 threads x 256 yields: v0-v31 and 5 CSRs OK");
    CHECK(signal(SIGUSR1,handler)!=SIG_ERR);
    CHECK(!registers(7,getpid()) && handled==SIGUSR1);
    puts("signal return OK");
    puts("XTHEAD_PROBE_PASS");
    return 0;
}
