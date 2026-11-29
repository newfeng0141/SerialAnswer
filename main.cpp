#include<cstdio>
#include<cstdint>
#include<cstring>
#include<cstdlib>
#include<cerrno>
#include<sys/select.h>
#include<fcntl.h>
#include <iostream>
#include<unistd.h>
#include<termios.h>
#include <vector>
#include<sstream>
using namespace std;
static const unsigned char SYNC0=0xA5; // 同步头第1字节
static const unsigned char SYNC1=0x5A;
static const unsigned char VER=0x03;    // 协议版本
static const int MAX_FRAME=8+255;      // 一帧最大字节数

static unsigned short crc16(const unsigned char* p,int n) {     //CRC计算。参数：宽度、多项式、初值、反射、输出异或  //宽度16
    unsigned short crc=0xFFFF;      //初值
    for (int i=0;i<n;i++) {     //1字节==8bit，所以8轮。
        crc^=(unsigned short)p[i]<<8;                          //高位先走"的方向，就叫非反射（normal）
        for (int k=0;k<8;k++) {
            if (crc& 0x8000) {                              //手册规定无反射，看最高位
                 crc=(unsigned short)((crc<<1)^0x1021);  //多项式
            }else {
                crc=(unsigned short)(crc<<1);
            }                                            //无异或

        }
    }
    return crc;
}
static int build_frame(unsigned char type,unsigned char seq,const unsigned char* data,int dlen,unsigned char*out) {
    if (dlen<0||dlen>255)return 0;              //out[]是缓冲区
    out[0]=SYNC0;
    out[1]=SYNC1;                              //包头
    out[2]=VER;                                //版本
    out[3]=type;                              //接口号
    out[4]=seq;                               //序号
    out[5]=(unsigned char)dlen;               //载荷长度
    for (int i=0;i<dlen;i++) {               //data
        out[6+i]=data[i];
    }
    unsigned short c=crc16(out+2,4+dlen);
    out[6+dlen]=(unsigned char)(c& 0xFF);
    out[7+dlen]=(unsigned char)(c>>8);
    return 8+dlen;
}
static int open_serial(const char* path) {       //每一个系统调用的第一个参数都是 fd（进程表中的下标）——内核看到这个整数，就去第①层查表 → 找到第②层状态 → 操作第③层设备
    int fd=open(path,O_RDWR|O_NOCTTY);      //Linux 内核开发者写死的接口约定。（flags)标志位
    if (fd < 0) { perror("open"); return -1; }

    struct termios tio;
    if (tcgetattr(fd, &tio) != 0) { perror("tcgetattr"); close(fd); return -1; }

    cfmakeraw(&tio);
    cfsetispeed(&tio, B115200);             //波特率
    cfsetospeed(&tio, B115200);
    tio.c_cflag |= (CLOCAL | CREAD);              //置1
    tio.c_cflag &= ~(PARENB | CSTOPB | CSIZE);    //清0
    tio.c_cflag |= CS8;                           //置1
    tio.c_cc[VMIN] =0;                            //非阻塞读
    tio.c_cc[VTIME]=0;//和后面的select配合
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

        unsigned char b=0;
        ssize_t n=read(fd,&b,1);
        if (n==1)return (int)b;
        if (n<0&&errno==EINTR)continue;
        return -1;
    }
}

static void hexdump(const char* tag,const unsigned char*p,int n);

static int read_frame(int fd,unsigned char* buf,int cap,int timeout_ms) {
    int prev=-1;
    for (;;) {
        int b=read_byte(fd,timeout_ms);
        if (b<0)return -1;
        if (prev==SYNC0&&b==SYNC1)break;
        prev=b;
    }
    buf[0]=SYNC0;
    buf[1]=SYNC1;
    for (int i=2;i<6;i++) {
        int b=read_byte(fd,200);
        if (b<0)return -1;
        buf[i]=(unsigned char)b;
    }

    int len=buf[5];
    int total=8+len;
    if (total>cap)return -1;
    for (int i=0;i<len+2;i++) {
        int b=read_byte(fd,200);
        if (b<0)return -1;
        buf[6+i]=(unsigned char)b;
    }
    unsigned short want=crc16(buf+2,4+len);
    unsigned short got=(unsigned short)(buf[6+len]|(buf[7+len]<<8));
    if (want!=got) {
        hexdump("RAW: ", buf, 8 + len);
        printf("[CRC]not correct,exp%04x,recieve%04x\n",(unsigned)want,(unsigned)got);
        return -2;
    }
    return total;

}


static unsigned short u16(const unsigned char*p,int i) {
    return (unsigned short)(p[i]|p[i+1]<<8);
}


static float f32(const unsigned char*p,int i) {
    unsigned int bits=(unsigned int)p[i]
                        |((unsigned int)p[i+1]<<8)
                        |((unsigned int)p[i+2]<<16)
                        |((unsigned int)p[i+3]<<24);
    float v;
    std::memcpy(&v,&bits,sizeof(v));
    return v;
}

static void hexdump(const char* tag,const unsigned char*p,int n) {
    printf("%s",tag);
    for (int i=0;i<n;i++)printf("%02x",(unsigned)p[i]);
    printf("\n");
}

static void show_reply(const unsigned char*f,int n) {
    if (n<8){printf("回条太短\n");return;}
    int len=f[5];
    const unsigned char*p=f+6;
    printf("TYPE=%02x SEQ=%d LEN=%d\n",(unsigned)f[3],f[4],len);

    switch (f[3]) {
        case 0x81:
            if (len < 20) {
                printf("载荷长度不足\n");
                break;
            }
            printf("铭牌：星图=%d 粗角=%.1f/%.1f/%.1f 轴速=%.2f 门限=%d\n",
                   u16(p, 0), f32(p, 2), f32(p, 6), f32(p, 10), f32(p, 14), u16(p, 18));
            break;

        case 0xA0:
            if (len < 9) {
                printf("  载荷长度不足\n");
                break;
            }
            printf("  定向: 实测角=%.1f 目标角=%.1f %s\n", f32(p, 0), f32(p, 4), p[8] ? "转动中" : "已停稳");
            break;

        case 0x82:
            if (len < 18) {
                printf("  载荷长度不足\n");
                break;
            }
            printf("  取样: 样本号=%d 实测角=%.1f 目标角=%.1f 光强=%d/%d/%d %s 刻度=%d\n",
            u16(p, 0), f32(p, 2), f32(p, 6), u16(p, 10), u16(p, 12), u16(p, 14),
            p[16] ? "转动中" : "已停稳", p[17]);
            break;

        case 0x83:
            if (len < 14) { printf("  载荷长度不足\n"); break; }
            printf("  底账: 扫描=%d/%d/%d 留档=%d/%d/%d 刻度=%d 星门=%s\n",
            u16(p, 0), u16(p, 2), u16(p, 4),
            u16(p, 6), u16(p, 8), u16(p, 10), p[12],
            p[13] ? "已开" : "未开");
            break;

        case 0x80:
            if (len < 3) { printf("  载荷长度不足\n"); break; }
            printf("  应答: 原接口=%02X 状态码=%02X 刻度=%d\n",
               (unsigned)p[0], (unsigned)p[1], p[2]);
            break;

        default:
            printf("unknow_type\n");
    }
}

int main(int argc,char** argv) {
    if (argc!=2){printf("用法: %s /dev/pts/3\n", argv[0]);return 1;};
    int fd=open_serial(argv[1]);
    if (fd<0)return 1;

    setvbuf(stdout,nullptr,_IONBF,0);
    printf("已连 %s（115200 8N1）。输入 TYPE SEQ [DATA...]，q 退出。\n", argv[1]);


    for (;;) {
        printf(">");
        string line;
        if (!getline(cin,line))break;
        if (line.empty()) continue;
        if (line[0]=='q'||line[0]=='Q')break;


        vector<uint8_t> data;
        unsigned char type=0,seq=0;
        istringstream iss(line);
        unsigned int value = 0;
        int cnt = 0;
        while (iss>>hex>>value) {
            if (cnt==0)type=static_cast<unsigned char>(value);
            else if (cnt==1)seq=static_cast<unsigned char>(value);
            else if (data.size() < 256) data.push_back(static_cast<uint8_t>(value));
            ++cnt;
        }
        if (cnt<2) {
            printf("至少输入 TYPE 和 SEQ\n");
            continue;
        }
        std::vector<uint8_t> frame(MAX_FRAME);
        const int n = build_frame(type, seq,
                                  data.data(), static_cast<int>(data.size()),
                                  frame.data());
        if (n == 0) {
            std::printf("  载荷太长（>255）\n");
            continue;
        }
        frame.resize(static_cast<std::size_t>(n));
        hexdump("TX: ", frame.data(), n);

        const ssize_t written = write(fd, frame.data(), frame.size());
        if (written != n) {
            std::perror("write");
            continue;
        }

        std::vector<uint8_t> reply(MAX_FRAME);
        const int m = read_frame(fd, reply.data(), static_cast<int>(reply.size()), 1500);
        if (m == -1) {
            std::printf("  回条超时\n");
            continue;
        }
        if (m < 0) continue;

        hexdump("RX: ", reply.data(), m);
        show_reply(reply.data(), m);
    }

    close(fd);
    return 0;

}

