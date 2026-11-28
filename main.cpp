#include<cstdio>
#include<cstdint>
#include<cstring>
#include<cstdlib>
#include<cerrno>
#include<sys/select.h>
#include<fcntl.h>
#include<unistd.h>
#include<termios.h>

static const unsigned char SYNC0=0xA5;
static const unsigned char SYNC1=0x5A;
static const unsigned char VER=0x03;
static const int MAX_FRAME=8+255;

static unsigned short crc16(const unsigned char* p,int n) {
    unsigned short crc=0xFFFF;
    for (int i=0;i<n;i++) {
        crc^=(unsigned short)p[i]<<8;
        for (int k=0;k<8;k++) {
            if (crc& 0x8000) {
                 crc=(unsigned short)((crc<<1)^0x1021);
            }else {
                crc=(unsigned short)(crc<<1);
            }

        }
    }
    return crc;
}
static int build_frame(unsigned char type,unsigned char seq,const unsigned char* data,int dlen,unsigned char*out) {
    if (dlen<0||dlen>255)return 0;
    out[0]=SYNC0;
    out[1]=SYNC1;
    out[2]=VER;
    out[3]=type;
    out[4]=seq;
    out[5]=(unsigned char)dlen;
    for (int i=0;i<dlen;i++) {
        out[6+i]=data[i];
    }
    unsigned short c=crc16(out+2,4+dlen);
    out[6+dlen]=(unsigned char)(c& 0xFF);
    out[7+dlen]=(unsigned char)(c>>8);
    return 8+dlen;
}
static int open_serial(const char* path) {
    int fd=open(path,O_RDWR|O_NOCTTY);
    if (fd < 0) { perror("open"); return -1; }

    struct termios tio;
    if (tcgetattr(fd, &tio) != 0) { perror("tcgetattr"); close(fd); return -1; }

    cfmakeraw(&tio);
    cfsetispeed(&tio, B115200);
    cfsetospeed(&tio, B115200);
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cflag &= ~(PARENB | CSTOPB | CSIZE);
    tio.c_cflag |= CS8;
    tio.c_cc[VMIN] =0;
    tio.c_cc[VTIME]=0;
    if (tcsetattr(fd, TCSANOW, &tio) != 0) { perror("tcsetattr"); close(fd); return -1; }
    return fd;
}

static int read_byte(int fd, int timeout_ms) {
    for (;;) {
        fd_set set;
        FD_ZERO(&set);
        FD_SET(fd, &set);
        struct timeval tv;
        tv.tv_sec =timeout_ms/1000;
        tv.tv_usec=(timeout_ms % 1000)*1000;

        int r=select(fd+1,&set,nullptr,nullptr,&tv);
        if (r<0&&errno==EINTR)continue;
        if (r<=0)return  -1;

    }
}
static int read_byte(int fd, int timeout_ms) {
    for (;;) {
        fd_set set;
        FD_ZERO(&set);
        FD_SET(fd, &set);
        struct timeval tv;
        tv.tv_sec =timeout_ms/1000;
        tv.tv_usec=(timeout_ms % 1000)*1000;
        
        int r=select(fd+1,&set,nullptr,nullptr,&tv);
        if (r<0&&errno==EINTR)continue;
        if (r<=0)return  -1;
        
    }
}
