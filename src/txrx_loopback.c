// Minimal libiio TX(cyclic)+RX loopback for no-OS AD9361 over serial.
#include <iio.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
int main(int argc,char**argv){
  const char*uri=argv[1]; const char*txf=argv[2]; const char*rxf=argv[3];
  int Ntx=atoi(argv[4]); int Nrx=atoi(argv[5]);
  struct iio_context*ctx=iio_create_context_from_uri(uri);
  if(!ctx){fprintf(stderr,"no ctx\n");return 1;}
  iio_context_set_timeout(ctx,60000);
  struct iio_device*tx=iio_context_find_device(ctx,"cf-ad9361-dds-core-lpc");
  struct iio_device*rx=iio_context_find_device(ctx,"cf-ad9361-lpc");
  if(!tx||!rx){fprintf(stderr,"no dev tx=%p rx=%p\n",(void*)tx,(void*)rx);return 1;}
  struct iio_channel*t0=iio_device_find_channel(tx,"voltage0",true);
  struct iio_channel*t1=iio_device_find_channel(tx,"voltage1",true);
  struct iio_channel*r0=iio_device_find_channel(rx,"voltage0",false);
  struct iio_channel*r1=iio_device_find_channel(rx,"voltage1",false);
  if(!t0||!t1||!r0||!r1){fprintf(stderr,"no chans\n");return 1;}
  iio_channel_enable(t0);iio_channel_enable(t1);
  iio_channel_enable(r0);iio_channel_enable(r1);
  // ---- TX cyclic ----
  struct iio_buffer*tb=iio_device_create_buffer(tx,Ntx,true);
  if(!tb){fprintf(stderr,"no txbuf\n");return 1;}
  FILE*f=fopen(txf,"rb"); char*ts=(char*)iio_buffer_start(tb);
  size_t tbytes=(char*)iio_buffer_end(tb)-ts;
  size_t rd=fread(ts,1,tbytes,f); fclose(f);
  fprintf(stderr,"TX buf %zu bytes, loaded %zu\n",tbytes,rd);
  ssize_t p=iio_buffer_push(tb);
  fprintf(stderr,"tx push=%zd (cyclic running)\n",p);
  // ---- RX capture: refill a few to flush pipeline, keep last ----
  struct iio_buffer*rb=iio_device_create_buffer(rx,Nrx,false);
  if(!rb){fprintf(stderr,"no rxbuf\n");return 1;}
  ssize_t nr=0;
  for(int k=0;k<2;k++){ nr=iio_buffer_refill(rb); fprintf(stderr,"rx refill %d = %zd\n",k,nr); }
  char*rs=(char*)iio_buffer_start(rb); size_t rbytes=(char*)iio_buffer_end(rb)-rs;
  fprintf(stderr,"rbytes=%zu rs=%p\n",rbytes,(void*)rs);
  FILE*g=fopen(rxf,"wb"); if(!g){perror("fopen");return 2;}
  size_t wr2=fwrite(rs,1,rbytes,g); fclose(g);
  fprintf(stderr,"RX wrote %zu bytes to %s\n",wr2,rxf); fflush(stderr);
  _exit(0);
}
