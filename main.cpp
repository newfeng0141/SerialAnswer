// ============================================================
// 星门织仪 · 串口工具（现代 C++17 · 单文件 · 详细注释版）
//
// 说明：代码与原版 answer_modern.cpp 一字不改，只在旁边加注释。
//       注释重点放在「为什么这么写」，尤其是最近问过的几个点：
//       constexpr / uint8_t、两个 static_cast、三元两分支、
//       const& 传参、optional、RAII、[[nodiscard]]、f.size()-4。
//
// 编译：g++ -std=c++17 -Wall -Wextra -O2 answer_modern.cpp -o answer
// 运行：./answer /dev/pts/3
//
// 与 C 版逐块对应：
//   ① 常量 ② CRC ③ 组帧 ④ 串口(RAII) ⑤ 读字节 ⑥ 读帧 ⑦ 取字段 ⑧ 打印 ⑨ 主循环
// 只做机械活：组帧 / 收发 / 拆字段。差角、方向、入账、开门由人判断。
// ============================================================

// ---------- 头文件：分两类看 ----------
// 前 9 个是 C++ 标准库；后 4 个是 Linux 系统头（CLion 用 MinGW 会标红，WSL 里正常）。
#include <cerrno>      // errno / EINTR：系统调用的错误码
#include <cstdint>     // std::uint8_t / uint16_t / uint32_t：精确宽度的整数别名
#include <cstdio>      // std::printf / std::perror / stdout / stdin
#include <cstring>     // std::memcpy：按位搬运字节（f32 里用）
#include <iostream>    // std::cin / std::getline：读一行输入（上一版漏过这个，补上了）
#include <optional>    // std::optional / std::nullopt：可能有值、可能为空
#include <sstream>     // std::istringstream：把字符串当输入流拆成数字
#include <string>      // std::string：动态字符串
#include <vector>      // std::vector：动态数组

#include <fcntl.h>     // open / O_RDWR / O_NOCTTY
#include <sys/select.h>// select / fd_set / FD_ZERO / FD_SET / timeval
#include <termios.h>   // termios / tcgetattr / cfmakeraw / tcsetattr / B115200
#include <unistd.h>    // read / write / close

// 不用 using namespace std：避免名字冲突（std::count 和你自己的 count 会撞车）。
// 三种前缀写明名字来源：sw:: = 本项目，std:: = 标准库，:: = 全局(C 系统库)。
namespace sw {         // 匿名之外的具名命名空间：把本项目的函数装进去，和外部隔离

// ---------- ① 常量 ----------
// constexpr = 编译期就算好的常量。比 static const 强：
//   编译器会检查你确实给了常量表达式，能用在数组大小、case 标签等必须编译期有值的地方。
// uint8_t / uint16_t / size_t 是「精确宽度的整数别名」，不是新类型：
//   uint8_t  = unsigned char（1 字节），uint16_t = unsigned short（2 字节）
//   size_t   = 无符号整数，专门表示大小/下标（vector::size() 返回它）
constexpr std::uint8_t  SYNC0     = 0xA5;
constexpr std::uint8_t  SYNC1     = 0x5A;
constexpr std::uint8_t  VER       = 0x03;
constexpr std::size_t   MAX_DATA  = 255;           // LEN 只有 1 字节，最大 255
constexpr std::size_t   MAX_FRAME = 8 + MAX_DATA;  // 6头 + 255数据 + 2CRC = 263
constexpr std::uint16_t CRC_INIT  = 0xFFFF;        // CRC-16/CCITT-FALSE 的初值
constexpr std::uint16_t CRC_POLY  = 0x1021;        // 多项式 x^16+x^12+x^5+1

// ---------- ② CRC-16/CCITT-FALSE ----------
// init=0xFFFF, poly=0x1021, 不反射, xorout=0；算 VER..DATA，不含 A5 5A
// 自测：crc16("123456789", 9) == 0x29B1（手册底样）
// 参数：
//   p — 指向字节数组的指针（const：只读不改）
//   n — 字节数（std::size_t：长度类型）
std::uint16_t crc16(const std::uint8_t* p, std::size_t n) {
    std::uint16_t crc = CRC_INIT;                  // 16 位寄存器，装余数
    for (std::size_t i = 0; i < n; ++i) {           // 每个字节做一轮「进寄存器 + 8 轮移位」
        // 这行 = C 版 crc ^= (unsigned short)p[i] << 8;，从内到外四层：
        //   ① static_cast<uint16_t>(p[i])：字节 0x34 扩成 16 位 → 0x0034（声明宽度）
        //   ② << 8：左移 8 位搬到高 8 位 → 0x3400（乘 256）
        //   ③ crc ^ (...)：异或进寄存器，0xFFFF ^ 0x3400 = 0xCBFF（字节进寄存器）
        //   ④ 外层 static_cast<uint16_t>：结果截回 16 位，写回 crc
        // 两个 cast 技术上可省（uint8_t/uint16_t 都会自动提升成 int），
        // 但写明宽度是「这是 16 位算法」的意图声明，和内循环风格一致。
        // ★ 位置别放错：不能写 static_cast<uint8_t>(p[i] << 8)，那会把 0x3400 截成 0。
        crc = static_cast<std::uint16_t>(crc ^ (static_cast<std::uint16_t>(p[i]) << 8));
        for (int k = 0; k < 8; ++k) {              // 一字节 8 个 bit，每个 bit 处理一轮
            // 三元运算符 ? : = C 里就有的「条件 ? 真值 : 假值」。
            // 判断位 = 溢出位：下面要做 crc << 1（左移），最高位会被挤出 16 位寄存器。
            //   crc & 0x8000 只有 bit15 是 1 → 测的就是「即将被移出去的那一位」。
            //   挤出 1 → 当前项够减 → 异或多项式消项；挤出 0 → 只移位。
            // 实测：CBFF(高位1) → <<1=197FE(17位) → ^1021=187DF → 截回=87DF
            //       6EFF(高位0) → <<1=0DDFE       → 不异或     → 截回=DDFE
            // 外层 cast 砍掉第 17 位：模 2 除法每步只保留 16 位余数。
            crc = (crc & 0x8000)
                    ? static_cast<std::uint16_t>((crc << 1) ^ CRC_POLY)
                    : static_cast<std::uint16_t>(crc << 1);
        }
    }
    return crc;
}

// ---------- ③ 组帧 ----------
// 返回整帧；载荷超过 255 返回空 vector（LEN 装不下，不静默截断）
// 参数 payload 的类型是 const std::vector<std::uint8_t>&：
//   std::vector<uint8_t> = 动态字节数组；& = 引用，不拷贝 main 里的原数组；
//   const = 只读，函数里 push_back 会编译失败。
//   .size() 自带长度，取代 C 版的 dlen 参数。
std::vector<std::uint8_t> makeFrame(std::uint8_t type, std::uint8_t seq,
                                    const std::vector<std::uint8_t>& payload) {
    if (payload.size() > MAX_DATA) return {};      // {} = 返回空 vector，表示组帧失败
    // 花括号初始化：按顺序列出前 6 个字节（同步2 + VER + TYPE + SEQ + LEN）。
    // 最后一个 static_cast<uint8_t>：size_t → 1 字节，上面已检查 <=255 所以安全。
    std::vector<std::uint8_t> f{SYNC0, SYNC1, VER, type, seq,
                                static_cast<std::uint8_t>(payload.size())};
    f.insert(f.end(), payload.begin(), payload.end());  // 把载荷整段拷到帧尾（当前还没 CRC）
    // 此时 f 里是 6头 + DATA，还没有 CRC。
    // f.data()+2：跳过 A5 5A，从 VER 开始算；f.size()-2：去掉末尾...等等，
    // 注意此刻 f.size() = 6 + len，减 2 正好 = 4 + len = VER+TYPE+SEQ+LEN+DATA。
    const std::uint16_t c = crc16(f.data() + 2, f.size() - 2);
    f.push_back(static_cast<std::uint8_t>(c & 0xFF));   // CRC 低字节先行：先放低 8 位
    f.push_back(static_cast<std::uint8_t>(c >> 8));     // 再放高 8 位
    return f;                                      // 直接返回 vector，不用输出参数
}

// ---------- ④ 串口：RAII ----------
// C 版要自己 close；这里 fd 跟着对象走，任何提前 return 都不会漏（这就是 RAII）。
class Serial {
public:                                            // 按你的习惯：public 方法在前
    explicit Serial(const char* path) {            // explicit：禁止 Serial s = path; 隐式构造
        fd_ = ::open(path, O_RDWR | O_NOCTTY);     // ::open = 全局作用域的 C 系统函数
        if (fd_ < 0) { std::perror("open"); return; }
                                                   // fd 是「通行证」：open 返回的小整数，
                                                   // 后续 read/write/tcsetattr 全靠它查内核的表。

        termios t{};                               // {} = 全部字段零初始化，比 memset 安全
        if (::tcgetattr(fd_, &t) != 0) { std::perror("tcgetattr"); reset(); return; }
                                                   // 先读旧配置再改，别拿空白结构体硬写
        ::cfmakeraw(&t);                           // 关回显/行缓冲：二进制帧必须（关键那行）
        ::cfsetispeed(&t, B115200);
        ::cfsetospeed(&t, B115200);
        t.c_cflag |= (CLOCAL | CREAD);             // |= 置 1：本地连接、允许接收
        t.c_cflag &= ~(PARENB | CSTOPB | CSIZE);   // &=~ 清 0：无校验、1停止位、宽度归零
        t.c_cflag |= CS8;                          // 再置 1：8 数据位（先清后设，像换挡回空挡）
        t.c_cc[VMIN]  = 0;                         // 不阻塞，等多久交给 select
        t.c_cc[VTIME] = 0;
        if (::tcsetattr(fd_, TCSANOW, &t) != 0) { std::perror("tcsetattr"); reset(); }
                                                   // tcsetattr 才真正提交给内核 → 驱动 → 芯片
    }
    ~Serial() { reset(); }                         // 析构函数：对象离开作用域自动 close
    Serial(const Serial&)            = delete;     // 禁拷贝：两个对象持有同一 fd 会双重 close
    Serial& operator=(const Serial&) = delete;     // 禁赋值：同上

    [[nodiscard]] bool ok() const { return fd_ >= 0; }  // [[nodiscard]]：返回值不用就警告
    [[nodiscard]] int  fd() const { return fd_; }       // const 成员函数：承诺不改对象数据

    [[nodiscard]] bool send(const std::vector<std::uint8_t>& f) const {
        std::size_t sent = 0;
        while (sent < f.size()) {                       // write 可能只写一部分，要补写
            const ssize_t n = ::write(fd_, f.data() + sent, f.size() - sent);
                                                        // ssize_t = 有符号 size，能返回 -1
            if (n < 0) { if (errno == EINTR) continue; return false; }
                                                        // EINTR = 被信号打断，不是故障，重试
            sent += static_cast<std::size_t>(n);         // 有符号 → 无符号，已确认 n>0
        }
        return true;
    }

private:                                           // 数据成员藏起来，防外部误改
    void reset() { if (fd_ >= 0) { ::close(fd_); fd_ = -1; } }
    int fd_ = -1;                                  // 成员初值 C++11 起可直接写，不用构造里再赋
};

// ---------- ⑤ 读一个字节 ----------
// optional：有没有值由类型说清楚，不用记 -1 的含义。
//   std::optional<uint8_t> 要么装着一个字节（0~255），要么是 std::nullopt（空）。
//   用 if (!b) 判断有没有；用 *b 把里面的值取出来。
std::optional<std::uint8_t> readByte(int fd, int ms) {
    for (;;) {                                     // 无限循环，只为 EINTR 时 continue 重来
        fd_set set;                                // 兴趣清单：装要盯的 fd
        FD_ZERO(&set);                             // 清空（长得像函数，其实是宏）
        FD_SET(fd, &set);                          // 加入串口 fd
        timeval tv{ms / 1000, (ms % 1000) * 1000}; // {秒, 微秒}；select 会改写它，不能加 const
        const int r = ::select(fd + 1, &set, nullptr, nullptr, &tv);
                                                   // 参数1 = 最大 fd+1；中间两个 nullptr = 不关心可写/异常
        if (r < 0 && errno == EINTR) continue;     // 被信号打断，重来
        if (r <= 0) return std::nullopt;           // 0=超时，<0=真错误 → 都当「没读到」

        std::uint8_t b = 0;
        const ssize_t n = ::read(fd, &b, 1);       // 只取 1 字节，返回实际读到的字节数
        if (n == 1) return b;                      // 成功，把字节装进 optional
        if (n < 0 && errno == EINTR) continue;
        return std::nullopt;                       // 没读到 ≠ 读到 0x00（否则整帧错位）
    }
}

// ---------- ⑥ 读一整帧 ----------
// 字节流没有边界：先滑窗对齐 A5 5A，再按 LEN 收尾。
// 返回 optional<vector<uint8_t>>：成功装整帧，失败（超时/CRC 不符）为空。
std::optional<std::vector<std::uint8_t>> readFrame(int fd, int ms) {
    std::vector<std::uint8_t> f;
    f.reserve(MAX_FRAME);                          // 预留 263 字节，避免反复扩容

    int prev = -1;                                 // 上一个字节；-1 不可能和合法字节 0~255 混淆
    for (;;) {
        const auto b = readByte(fd, ms);           // auto：编译器推出 optional<uint8_t>，不用写长类型
        if (!b) return std::nullopt;               // 超时
        if (prev == SYNC0 && *b == SYNC1) break;   // 上一个 A5 + 当前 5A → 帧头找到
        prev = *b;                                 // 滑动：当前字节成为「上一个」，不漏重叠 A5 A5 5A
    }
    f.push_back(SYNC0);                            // 帧头已读到但没存，手动补回 buf[0]
    f.push_back(SYNC1);
    for (int i = 0; i < 4; ++i) {                  // VER TYPE SEQ LEN
        const auto b = readByte(fd, 200);          // 帧头到了，后面字节紧跟着来，短超时即可
        if (!b) return std::nullopt;
        f.push_back(*b);
    }

    const std::size_t len = f[5];                  // 从 LEN 字段得知后面有多少数据
    for (std::size_t i = 0; i < len + 2; ++i) {    // DATA + CRC（这个 +2 别再漏）
                                                   // ★ 你真实踩过的坑：写 i<len 会漏读 2 字节 CRC，
                                                   //   下面取 CRC 时读到未初始化的位置，每条回条都被丢。
        const auto b = readByte(fd, 200);
        if (!b) return std::nullopt;
        f.push_back(*b);
    }

    // 现在 f.size() = 8 + len（6头 + len数据 + 2CRC）。
    // CRC 范围是 VER..DATA = 4 + len 字节 = (8+len) - 4 → 所以是 size-4，不是 size-2。
    const std::uint16_t want = crc16(f.data() + 2, f.size() - 4);
    const std::uint16_t got  = static_cast<std::uint16_t>(
        f[6 + len] | (static_cast<std::uint16_t>(f[7 + len]) << 8));
                                                   // 小端还原帧尾：低字节在前，高字节左移 8 位
    if (want != got) {
        std::printf("  [CRC] 期望 %04X，收到 %04X\n",
                    static_cast<unsigned>(want), static_cast<unsigned>(got));
                                                   // uint16_t 传给 printf 会提升成 int，
                                                   // 显式转 unsigned 和 %X 期望的类型匹配
        return std::nullopt;                       // CRC 不符 → 整帧丢弃
    }
    return f;                                      // 成功，返回整帧
}

// ---------- ⑦ 取字段（小端） ----------
// 手册规定「多字节字段低字节先行」，所以 p[0] 是最低位。
// p[i+1] 左移 8 位搬到高 8 位，两半的 1 不重叠，| 就是拼接（不是相加）。
std::uint16_t u16(const std::uint8_t* p) {
    return static_cast<std::uint16_t>(p[0] | (static_cast<std::uint16_t>(p[1]) << 8));
}

float f32(const std::uint8_t* p) {
    // 同一招的 4 字节版：分别移到 0/8/16/24 位拼成 32 位整数。
    // 注意「|」放行首只是排版——编译器忽略换行，只看分号。
    const std::uint32_t bits = static_cast<std::uint32_t>(p[0])
                             | (static_cast<std::uint32_t>(p[1]) << 8)
                             | (static_cast<std::uint32_t>(p[2]) << 16)
                             | (static_cast<std::uint32_t>(p[3]) << 24);
    // bits 不是角度值，是角度的 IEEE 754 编码：00 00 B4 42 → 0x42B40000（当整数看是 11 亿）。
    // memcpy 把 32 个 bit 原样搬进 float，让它按浮点规则解读 → 90.0。
    // 不能写 static_cast<float>(bits)（那是数值转换，得 11 亿）；
    // 不能写 *reinterpret_cast<float*>(&bits)（严格别名，未定义行为）。
    float v;
    std::memcpy(&v, &bits, sizeof v);
    return v;
}

// ---------- ⑧ 打印 ----------
void dump(const char* tag, const std::uint8_t* p, std::size_t n) {
    std::printf("%s", tag);
    for (std::size_t i = 0; i < n; ++i) std::printf("%02X", static_cast<unsigned>(p[i]));
                                                   // %02X = 十六进制大写、不足两位补 0
                                                   // uint8_t 转 unsigned 才和 %X 类型匹配
    std::putchar('\n');
}

// 五类回条的最小载荷长度；0 = 未知类型。
// 长度校验集中在这里，switch 里就不必每个 case 重复写 if (len < ...)。
std::size_t minLen(std::uint8_t type) {
    switch (type) {
    case 0x81: return 20;   // 铭牌
    case 0xA0: return 9;    // 定向
    case 0x82: return 18;   // 取样
    case 0x83: return 14;   // 底账
    case 0x80: return 3;    // 通用应答
    default:   return 0;
    }
}

void showReply(const std::vector<std::uint8_t>& f) {
    if (f.size() < 8) { std::printf("  回条太短\n"); return; }
    const std::size_t len = f[5];
    std::printf("  TYPE=%02X SEQ=%d LEN=%zu\n",
                static_cast<unsigned>(f[3]), f[4], len);
                                                   // TYPE 用 %X 和手册的十六进制对照；
                                                   // SEQ/LEN 是计数，用十进制；%zu 专门配 size_t

    const std::size_t need = minLen(f[3]);         // TYPE 决定用哪套解析规则
    if (need == 0)   { std::printf("  未知接口类型\n"); return; }
    if (len < need)  { std::printf("  载荷长度不足\n"); return; }
                                                   // 先校验长度，下面 u16(p+18) 才不会越界

    const std::uint8_t* p = f.data() + 6;          // 跳过 6 字节帧头，p 指向载荷第 0 字节
    switch (f[3]) {
    case 0x81:                                     // 铭牌 20B
        std::printf("  铭牌: 星图=%d 粗角=%.1f/%.1f/%.1f 轴速=%.2f 门限=%d\n",
                    u16(p), f32(p + 2), f32(p + 6), f32(p + 10), f32(p + 14), u16(p + 18));
        break;
    case 0xA0:                                     // 定向 9B
        std::printf("  定向: 实测角=%.1f 目标角=%.1f %s\n",
                    f32(p), f32(p + 4), p[8] ? "转动中" : "已停稳");
        break;
    case 0x82:                                     // 取样 18B
        std::printf("  取样: 样本号=%d 实测角=%.1f 目标角=%.1f 光强=%d/%d/%d %s 刻度=%d\n",
                    u16(p), f32(p + 2), f32(p + 6),
                    u16(p + 10), u16(p + 12), u16(p + 14),
                    p[16] ? "转动中" : "已停稳", p[17]);
        break;
    case 0x83:                                     // 底账 14B
        std::printf("  底账: 扫描=%d/%d/%d 留档=%d/%d/%d 刻度=%d 星门=%s\n",
                    u16(p), u16(p + 2), u16(p + 4),
                    u16(p + 6), u16(p + 8), u16(p + 10),
                    p[12], p[13] ? "已开" : "未开");
        break;
    case 0x80:                                     // 通用应答 3B
        std::printf("  应答: 原接口=%02X 状态码=%02X 刻度=%d\n",
                    static_cast<unsigned>(p[0]), static_cast<unsigned>(p[1]), p[2]);
        break;
    }
}

}  // namespace sw

// ---------- ⑨ 主循环 ----------
int main(int argc, char** argv) {
    // argc = 参数个数（含程序名），argv = 参数数组。必须是 2 个：程序名 + 串口路径。
    if (argc != 2) {
        std::printf("用法: %s /dev/pts/N\n", argv[0]);
        return 1;
    }

    sw::Serial serial(argv[1]);                  // 构造即打开；析构即关闭（RAII）
    if (!serial.ok()) return 1;

    std::setvbuf(stdout, nullptr, _IONBF, 0);    // 关缓冲："> " 提示不带换行，要立刻显示
    std::printf("已连 %s（115200 8N1）。输入 TYPE SEQ [DATA...]，q 退出。\n", argv[1]);

    for (;;) {
        std::printf("> ");
        std::string line;
        if (!std::getline(std::cin, line)) break; // EOF（Ctrl+D）才退出
        if (line.empty()) continue;               // 空行：读过之后才判断，避免 line[0] 越界
        if (line[0] == 'q' || line[0] == 'Q') break;

        // 拆一行十六进制：第 1 个 TYPE、第 2 个 SEQ、其余 DATA。
        // istringstream = 把字符串当输入流；>> hex >> v 按 16 进制读数，空格自动跳过。
        std::istringstream iss(line);
        std::vector<unsigned> nums;
        for (unsigned v; iss >> std::hex >> v;) nums.push_back(v);
        if (nums.size() < 2) { std::printf("  至少输入 TYPE 和 SEQ\n"); continue; }

        // 转成字节数组：先整体检查每个数 <= 0xFF，再逐个 push_back。
        // bad 标志：一旦发现越界就停，别静默截断（比如输入 100 会变成 0x00）。
        std::vector<std::uint8_t> payload;
        bool bad = false;
        for (std::size_t i = 0; i < nums.size() && !bad; ++i) {
            if (nums[i] > 0xFF) { bad = true; break; }
            if (i >= 2) payload.push_back(static_cast<std::uint8_t>(nums[i]));
        }
        if (bad) { std::printf("  每个字节必须在 00..FF\n"); continue; }

        // 组帧 → 发 → 收 → 拆
        const auto frame = sw::makeFrame(static_cast<std::uint8_t>(nums[0]),
                                         static_cast<std::uint8_t>(nums[1]), payload);
        if (frame.empty()) { std::printf("  载荷太长（>255）\n"); continue; }

        sw::dump("TX: ", frame.data(), frame.size());
        if (!serial.send(frame)) { std::perror("write"); continue; }

        const auto reply = sw::readFrame(serial.fd(), 1500);  // 等回条最多 1.5 秒
        if (!reply) continue;                        // 超时/CRC 失败，内部已打印原因

        sw::dump("RX: ", reply->data(), reply->size());  // optional 用 -> 访问里面的 vector
        sw::showReply(*reply);                       // * 取出 vector 本身
    }
    return 0;                                        // serial 析构自动 close
}
