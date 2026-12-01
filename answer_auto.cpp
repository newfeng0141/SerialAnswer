// ============================================================
// answer_auto.cpp —— 你那份 main.cpp 的副本 + 自动转向/自动校准
//
// 原文件 main.cpp 一个字没动；这份是"接了自动挡"的版本。
//   编译：g++ -std=c++17 -Wall -Wextra answer_auto.cpp -o answer_auto
//          （aim_helper.hpp 必须放在同一目录）
//   运行：./answer_auto /dev/pts/3
//
// 新增命令（以 / 开头，和原来的十六进制命令互不干扰）：
//   /a 262.6      自动转到 262.6°：反复发 20，直到回条显示"已停稳"
//   /s            取样一次：打印三路光强、偏差角度、建议的下一个角度
//   /c            自动校准三路：定向→取样→按偏差逼近→过线就 30 入账
//   /o            开门（先查 03 底账，三路留档都 ≥ 门限才允许）
//
// 其余照旧：01 01 / 20 02 9A 99 24 43 / q
// ============================================================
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
#include<ctime>
using namespace std;

#include "aim_helper.hpp"          // 角度<->字节、偏差、自动转向、回条解析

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

// ============================================================
// ↓↓↓ 以下是新增：把 aim_helper 接到你现有的收发上 ↓↓↓
// ============================================================

// 适配器：aim_helper 只认「send/recv」两个动作，这里把你的
// build_frame + write、read_frame 包一层，其余代码不用改。
class MyLink {
public:
    explicit MyLink(int fd) : fd_(fd) {}

    // 发一帧；返回是否写全
    bool send(std::uint8_t type, std::uint8_t seq,
              const std::vector<std::uint8_t>& payload) {
        std::vector<std::uint8_t> frame(MAX_FRAME);
        const int n = build_frame(type, seq, payload.data(),
                                  static_cast<int>(payload.size()), frame.data());
        if (n == 0) return false;
        tcflush(fd_, TCIFLUSH);                       // 发前清残字节
        const ssize_t w = write(fd_, frame.data(), static_cast<std::size_t>(n));
        return w == n;
    }

    // 收一帧；失败（超时/CRC 错）返回 nullopt，交给上层重发
    std::optional<std::vector<std::uint8_t>> recv(int timeout_ms) {
        std::vector<std::uint8_t> buf(MAX_FRAME);
        const int m = read_frame(fd_, buf.data(), static_cast<int>(buf.size()), timeout_ms);
        if (m <= 0) return std::nullopt;
        buf.resize(static_cast<std::size_t>(m));
        return buf;
    }

private:
    int fd_;
};

// 当前设备的铭牌信息（/c 要用到三路粗角和门限）
struct Nameplate {
    unsigned short star = 0;
    float coarse[3] = {0, 0, 0};
    float speed = 0;
    unsigned short threshold = 0;
};

static bool read_nameplate(MyLink& link, std::uint8_t& seq, Nameplate& np) {
    for (int attempt = 0; attempt < 3; ++attempt) {          // 噪声最多重发 3 次
        const std::uint8_t s = ++seq;
        if (!link.send(0x01, s, {})) return false;
        const auto f = link.recv(1500);
        if (!f || (*f)[4] != s || (*f)[3] != 0x81 || f->size() < 26) continue;
        const unsigned char* p = f->data() + 6;
        np.star = u16(p, 0);
        for (int i = 0; i < 3; ++i) np.coarse[i] = f32(p, 2 + 4 * i);
        np.speed = f32(p, 14);
        np.threshold = u16(p, 18);
        return true;
    }
    return false;
}

// 30 底片入账：样本号(2) + 通道(1) + 实测角(4) + 光强(2)
static bool archive_sample(MyLink& link, std::uint8_t& seq,
                           const aim::Sample& s, int channel,
                           float angle, unsigned short glow) {
    std::vector<std::uint8_t> payload;
    payload.push_back(0x01);                                         // 条目数 N=1（LEN = 1 + 9N，这个字节最容易漏！）
    payload.push_back(static_cast<std::uint8_t>(s.no & 0xFF));       // 样本号低字节
    payload.push_back(static_cast<std::uint8_t>(s.no >> 8));         // 样本号高字节
    payload.push_back(static_cast<std::uint8_t>(channel));
    const auto ab = aim::degToBytes(angle);                          // 角度 4 字节
    payload.insert(payload.end(), ab.begin(), ab.end());
    payload.push_back(static_cast<std::uint8_t>(glow & 0xFF));       // 光强低字节
    payload.push_back(static_cast<std::uint8_t>(glow >> 8));

    for (int attempt = 0; attempt < 3; ++attempt) {
        const std::uint8_t s2 = ++seq;
        if (!link.send(0x30, s2, payload)) return false;
        const auto f = link.recv(1500);
        if (!f || (*f)[4] != s2) continue;
        if ((*f)[3] == 0x80 && f->size() >= 9 && (*f)[7] == 0x00) return true;  // 状态码 00
    }
    return false;
}

// 读 03 底账：三路留档值 + 星门状态
struct Ledger {
    unsigned short archived[3] = {0, 0, 0};
    unsigned short scanned[3] = {0, 0, 0};
    bool gateOpen = false;
};

static bool read_ledger(MyLink& link, std::uint8_t& seq, Ledger& l) {
    for (int attempt = 0; attempt < 3; ++attempt) {
        const std::uint8_t s = ++seq;
        if (!link.send(0x03, s, {})) return false;
        const auto f = link.recv(1500);
        if (!f || (*f)[4] != s || (*f)[3] != 0x83 || f->size() < 22) continue;
        const unsigned char* p = f->data() + 6;
        for (int i = 0; i < 3; ++i) l.scanned[i] = u16(p, 2 * i);
        for (int i = 0; i < 3; ++i) l.archived[i] = u16(p, 6 + 2 * i);
        l.gateOpen = p[13] != 0;
        return true;
    }
    return false;
}

// 单路自动校准：定向 → 取样 → 按偏差逼近 → 过线入账
// 返回 true 表示这一路已经入账
static bool calibrate_one(MyLink& link, std::uint8_t& seq, int idx,
                          float coarse, unsigned short threshold) {
    printf("\n== 第 %d 路（粗角 %.1f°，门限 %u）==\n", idx + 1, coarse, threshold);

    float target = coarse;
    int dir = 1;                       // 试探方向：+1 顺时针，-1 逆时针
    float prevGlow = -1.0f;

    for (int iter = 0; iter < 6; ++iter) {
        // ① 自动转向：反复发 20 直到"已停稳"
        if (!aim::aimAndWait(link, target, seq)) {
            printf("  定向失败\n");
            return false;
        }
        // ② 取样
        const auto s = aim::sampleOnce(link, seq);
        if (!s) { printf("  取样失败\n"); return false; }
        const unsigned short g = s->glow[idx];
        printf("  光线 #%u：实测 %.1f° 光强 %u\n",
               static_cast<unsigned>(s->no), s->measured, static_cast<unsigned>(g));

        // ③ 过线就入账（样本号必须用回条里的）
        if (g >= threshold) {
            if (archive_sample(link, seq, *s, idx + 1, s->measured, g)) {
                printf("  ✅ 已入账：第 %d 路留档 %u\n", idx + 1, static_cast<unsigned>(g));
                return true;
            }
            // 30 的回条常会被噪声吞掉，别急着重发——查一次底账，已入账就算成功
            Ledger chk;
            if (read_ledger(link, seq, chk) && chk.archived[idx] >= threshold) {
                printf("  ✅ 底账确认：第 %d 路留档 %u\n", idx + 1,
                       static_cast<unsigned>(chk.archived[idx]));
                return true;
            }
            printf("  入账未确认，再取一次样本\n");
            continue;
        }

        // ④ 没过线：算偏差，决定下一次往哪转
        const float dev = aim::deviationDeg(g);       // (1000-光强)/20
        if (iter == 0) {
            target = s->measured + dev * dir;         // 第一次先猜一个方向
        } else if (static_cast<float>(g) > prevGlow) {
            target = s->measured + dev * dir;         // 光强变大 → 方向对，继续
        } else {
            dir = -dir;                               // 光强变小 → 掉头，步长减半
            target = s->measured + dev * 0.5f * static_cast<float>(dir);
        }
        prevGlow = static_cast<float>(g);
        printf("  偏差 %.1f°，下次定向到 %.1f°\n", dev, target);
    }
    printf("  这一路没能过线\n");
    return false;
}

// 自动校准三路（不自动开门）
static bool calibrate_all(MyLink& link, std::uint8_t& seq) {
    Nameplate np;
    if (!read_nameplate(link, seq, np)) { printf("读铭牌失败\n"); return false; }
    printf("星图=%u 门限=%u 轴速=%.1f\n粗角=%.1f / %.1f / %.1f\n",
           static_cast<unsigned>(np.star), static_cast<unsigned>(np.threshold), np.speed,
           np.coarse[0], np.coarse[1], np.coarse[2]);

    bool ok = true;
    for (int i = 0; i < 3; ++i)
        if (!calibrate_one(link, seq, i, np.coarse[i], np.threshold)) ok = false;

    Ledger l;
    if (read_ledger(link, seq, l)) {
        printf("\n留档：%u / %u / %u（门限 %u）  星门：%s\n",
               static_cast<unsigned>(l.archived[0]), static_cast<unsigned>(l.archived[1]),
               static_cast<unsigned>(l.archived[2]), static_cast<unsigned>(np.threshold),
               l.gateOpen ? "已开" : "未开");
    }
    printf("%s\n", ok ? "三路都已入账，可以 /o 开门（确认后再敲）" : "有通道未过线，先别开门");
    return ok;
}

// 开门：先查底账，三路都过线才发 40
static bool open_gate(MyLink& link, std::uint8_t& seq, unsigned short threshold) {
    Ledger l;
    if (!read_ledger(link, seq, l)) { printf("读底账失败\n"); return false; }
    if (l.archived[0] < threshold || l.archived[1] < threshold || l.archived[2] < threshold) {
        printf("三路留档未全部过线（%u/%u/%u，门限 %u），拒绝开门\n",
               static_cast<unsigned>(l.archived[0]), static_cast<unsigned>(l.archived[1]),
               static_cast<unsigned>(l.archived[2]), static_cast<unsigned>(threshold));
        return false;
    }
    for (int attempt = 0; attempt < 3; ++attempt) {
        const std::uint8_t s = ++seq;
        if (!link.send(0x40, s, {})) return false;
        const auto f = link.recv(1500);
        if (!f || (*f)[4] != s) continue;
        printf("开门应答：");
        show_reply(f->data(), static_cast<int>(f->size()));
        return true;
    }
    printf("开门无应答\n");
    return false;
}

int main(int argc,char** argv) {
    if (argc!=2){printf("用法: %s /dev/pts/3\n", argv[0]);return 1;};
    int fd=open_serial(argv[1]);
    if (fd<0)return 1;

    setvbuf(stdout,nullptr,_IONBF,0);
    printf("已连 %s（115200 8N1）。输入 TYPE SEQ [DATA...]，q 退出。\n", argv[1]);
    printf("新增命令：/a 262.6 自动转向  /s 取样  /c 自动校准三路  /o 开门\n");

    MyLink link(fd);            // 新增：给 aim_helper 用的链路适配器
    // 判题机要求 SEQ 严格递增（重复或倒退会回 80/06）。
    // 每次重启都从 1 开始会撞上它记住的旧序号，所以把上次用到的序号存文件里，
    // 下次接着往后加（文件 ~/.starweave_seq）。
    std::uint8_t autoSeq = 1;
    if (FILE* f = fopen("/home/lenovo/.starweave_seq", "r")) {
        int v = 0;
        if (fscanf(f, "%d", &v) == 1) autoSeq = static_cast<std::uint8_t>(v);
        fclose(f);
    }
    unsigned short lastThreshold = 960;   // 新增：记住门限，/o 要用

    for (;;) {
        printf(">");
        string line;
        if (!getline(cin,line))break;
        if (line.empty()) continue;
        if (line[0]=='q'||line[0]=='Q')break;

        // ---------- 新增：以 / 开头的自动命令 ----------
        if (line[0] == '/') {
            if (line.size() >= 2 && (line[1] == 'a' || line[1] == 'A')) {
                // /a 262.6 —— 自动转到指定角度（反复发 20 直到停稳）
                const double deg = atof(line.c_str() + 2);
                printf("  自动转向 %.1f° …\n", deg);
                if (auto st = aim::aimAndWait(link, static_cast<float>(deg), autoSeq))
                    printf("  停稳：实测 %.1f°（目标 %.1f°）\n", st->measured, st->target);
                else
                    printf("  转向失败（无有效回条）\n");
                continue;
            }
            if (line.size() >= 2 && (line[1] == 's' || line[1] == 'S')) {
                // /s —— 取样一次，打印偏差和建议角度
                if (auto s = aim::sampleOnce(link, autoSeq)) {
                    printf("  样本号=%u 实测=%.1f° 目标=%.1f°\n",
                           static_cast<unsigned>(s->no), s->measured, s->target);
                    for (int i = 0; i < 3; ++i)
                        printf("  第 %d 路：光强 %u，偏差 %.1f°%s\n", i + 1,
                               static_cast<unsigned>(s->glow[i]), aim::deviationDeg(s->glow[i]),
                               s->glow[i] >= 960 ? "  ✅" : "");
                    int dir = 1;
                    printf("  若第 1 路未过线，下次可试 %.1f°\n",
                           aim::nextTarget(s->measured, s->glow[0], dir));
                } else {
                    printf("  取样失败\n");
                }
                continue;
            }
            if (line.size() >= 2 && (line[1] == 'c' || line[1] == 'C')) {
                // /c —— 自动校准三路（入账，不自动开门）
                calibrate_all(link, autoSeq);
                continue;
            }
            if (line.size() >= 2 && (line[1] == 'o' || line[1] == 'O')) {
                // /o —— 开门前先查底账，避免误扣 15 分
                printf("  确认要开门吗？只有 3 次机会（输入 yes 继续）：");
                string ans;
                if (!getline(cin, ans) || (ans != "yes" && ans != "y")) {
                    printf("  已取消\n");
                    continue;
                }
                open_gate(link, autoSeq, lastThreshold);
                continue;
            }
            printf("未知命令（可用：/a 角度、/s、/c、/o）\n");
            continue;
        }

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
        tcflush(fd, TCIFLUSH);   // 发之前清掉接收缓冲里的残字节，防止上一帧的尾巴把这一帧顶歪
        const ssize_t written = write(fd, frame.data(), frame.size());
        if (written != n) {
            std::perror("write");
            continue;
        }

        std::vector<uint8_t> reply(MAX_FRAME);
        int m = read_frame(fd, reply.data(), static_cast<int>(reply.size()), 1500);
        if (m == -1) {
            std::printf("  回条超时\n");
            continue;
        }
        if (m == -2) {                       // CRC 不符：判题机模拟丢包，原帧重发一次
            tcflush(fd, TCIFLUSH);
            write(fd, frame.data(), frame.size());
            m = read_frame(fd, reply.data(), static_cast<int>(reply.size()), 1500);  // 补：重发后要再读
        }
        if (m < 0) continue;

        if (seq > autoSeq) autoSeq = seq;      // 手动命令用过更大的号，自动命令接着用

        // 顺手记住门限，给 /o 用（回条是铭牌时）
        if (m >= 26 && reply[3] == 0x81) lastThreshold = u16(reply.data() + 6, 18);

        hexdump("RX: ", reply.data(), m);
        show_reply(reply.data(), m);
    }

    if (FILE* f = fopen("/home/lenovo/.starweave_seq", "w")) {   // 记住这次的序号
        fprintf(f, "%d\n", static_cast<int>(autoSeq));
        fclose(f);
    }
    close(fd);
    return 0;
}
