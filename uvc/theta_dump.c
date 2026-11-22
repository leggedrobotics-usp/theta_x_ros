/* Minimal THETA UVC H.264 dumper: theta_dump <out.h264|-> [seconds] [fhd|uhd] [--framed]
 * Built against libuvc-theta (theta_uvc) + Ricoh's thetauvc.c patched for the
 * THETA X live-mode product ID 0x2717 (see setup.sh). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <signal.h>
#include <stdint.h>
#include <time.h>
#include "libuvc/libuvc.h"
#include "thetauvc.h"

static FILE *out; static volatile int stop; static long frames, bytes;
static struct timespec t0;
static int framed;
static void on_sig(int s){(void)s; stop=1;}
static void cb(uvc_frame_t *f, void *p){(void)p;
  if(!frames) clock_gettime(CLOCK_MONOTONIC,&t0);
  if (framed) {
    uint32_t size = f->data_bytes;
    unsigned char prefix[4] = {size, size >> 8, size >> 16, size >> 24};
    if (fwrite(prefix, 1, sizeof prefix, out) != sizeof prefix) { stop = 1; return; }
  }
  if (fwrite(f->data, 1, f->data_bytes, out) != f->data_bytes || fflush(out)) {
    stop = 1;
    return;
  }
  frames++;
  bytes += f->data_bytes;
}
int main(int argc,char**argv){
  const char*path=argc>1?argv[1]:"-"; int secs=argc>2?atoi(argv[2]):10;
  unsigned mode=(argc>3&&!strcmp(argv[3],"uhd"))?THETAUVC_MODE_UHD_2997:THETAUVC_MODE_FHD_2997;
  framed = argc > 4 && !strcmp(argv[4], "--framed");
  uvc_context_t*ctx; uvc_device_t*dev; uvc_device_handle_t*devh; uvc_stream_ctrl_t ctrl; uvc_error_t r;
  out=strcmp(path,"-")?fopen(path,"wb"):stdout; if(!out){perror("open");return 1;}
  signal(SIGINT,on_sig); signal(SIGTERM,on_sig);
  if((r=uvc_init(&ctx,NULL))){uvc_perror(r,"uvc_init");return 1;}
  thetauvc_print_devices(ctx,stderr);
  if((r=thetauvc_find_device(ctx,&dev,0))){uvc_perror(r,"find_device (is the camera in live-streaming mode?)");return 1;}
  if((r=uvc_open(dev,&devh))){uvc_perror(r,"uvc_open");return 1;}
  if((r=thetauvc_get_stream_ctrl_format_size(devh,mode,&ctrl))){uvc_perror(r,"get_stream_ctrl");return 1;}
  if((r=uvc_start_streaming(devh,&ctrl,cb,NULL,0))){uvc_perror(r,"start_streaming");return 1;}
  for (int i = 0; !stop && (secs == 0 || i < secs * 10);) {
    usleep(100000);
    if (secs) ++i;
  }
  uvc_stop_streaming(devh);
  struct timespec t1; clock_gettime(CLOCK_MONOTONIC,&t1);
  double dt=(t1.tv_sec-t0.tv_sec)+(t1.tv_nsec-t0.tv_nsec)/1e9;
  fprintf(stderr,"frames=%ld bytes=%ld elapsed=%.2fs fps=%.2f Mbps=%.2f\n",frames,bytes,dt,frames/dt,bytes*8/dt/1e6);
  uvc_close(devh); uvc_exit(ctx); if(out!=stdout) fclose(out); return 0;}
