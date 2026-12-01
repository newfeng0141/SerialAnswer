// ============================================================
// aim_helper.hpp —— 两个"翻译"函数 + 一个"自动转向"函数
//
//   ① 角度 <-> 4 字节小端 float       （你之前用 python 手算的那步）
//   ② 光强 -> 偏差角度                 （偏离峰顶 1° 掉 20 点）
//   ③ aimAndWait()：发 20 定向，轮询回条直到"已停稳"
//
// 头文件式，不碰你现有代码。使用时只要提供一个"链路"类 L，
// 满足两个方法即可（见文件末尾的适配说明）：
//   L.send(type, seq, payload)     -> bool
//   L.recv(timeout_ms)             -> std::optional<std::vector<std::uint8_t>>
// 这两句就是你 main.cpp 里 build_frame+write / read_frame 的包装。
// ============================================================
#pragma once

#include <cstdio>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <optional>
#include <unistd.h>
#include <vector>

namespace aim {

// ---------- ① 角度 <-> 4 字节（小端 float） ----------
inline std::vector<std::uint8_t> degToBytes(float deg) {
    std::uint32_t bits;
    std::memcpy(&bits, &deg, sizeof bits);          // 位模式，不做数值变换
    return {static_cast<std::uint8_t>(bits & 0xFF),
            static_cast<std::uint8_t>((bits >> 8) & 0xFF),
            static_cast<std::uint8_t>((bits >> 16) & 0xFF),
            static_cast<std::uint8_t>((bits >> 24) & 0xFF)};
}

inline float bytesToDeg(const std::uint8_t* p) {
    const std::uint32_t bits = static_cast<std::uint32_t>(p[0])
                             | (static_cast<std::uint32_t>(p[1]) << 8)
                             | (static_cast<std::uint32_t>(p[2]) << 16)
                             | (static_cast<std::uint32_t>(p[3]) << 24);
    float v;
    std::memcpy(&v, &bits, sizeof v);
    return v;
}

// 角度归一化到 [0, 360)：362.6 -> 2.6。设备只认这个范围
inline float wrapDeg(float deg) {
    deg = std::fmod(deg, 360.0f);
    if (deg < 0.0f) deg += 360.0f;
    return deg;
}

// ---------- ② 光强 -> 偏差角度 ----------
// 峰顶 1000，每偏 1° 掉 20 点；门限 960 即允许偏 2°
inline float deviationDeg(std::uint16_t glow) {
    const float d = (1000.0f - static_cast<float>(glow)) / 20.0f;
    return d > 0 ? d : 0.0f;
}

// 给出"下一次该往哪转"：measured 是刚测到的角，dir 是上一次的试探方向
inline float nextTarget(float measured, std::uint16_t glow, int& dir, float stepScale = 1.0f) {
    return wrapDeg(measured + deviationDeg(glow) * static_cast<float>(dir) * stepScale);
}

// ---------- 回条解析：20 定向（A0，9 字节） ----------
struct AimStatus {
    float measured = 0;
    float target = 0;
    bool turning = true;
};

inline std::optional<AimStatus> parseAim(const std::vector<std::uint8_t>& f) {
    if (f.size() < 17 || f[3] != 0xA0) return std::nullopt;
    const std::uint8_t* p = f.data() + 6;
    return AimStatus{bytesToDeg(p), bytesToDeg(p + 4), p[8] != 0};
}

// ---------- 回条解析：02 取样（82，18 字节） ----------
struct Sample {
    std::uint16_t no = 0;
    float measured = 0;
    float target = 0;
    std::uint16_t glow[3] = {0, 0, 0};
    bool stopped = false;
    std::uint8_t tick = 0;
};

inline std::optional<Sample> parseSample(const std::vector<std::uint8_t>& f) {
    if (f.size() < 26 || f[3] != 0x82) return std::nullopt;
    const std::uint8_t* p = f.data() + 6;
    Sample s;
    s.no = static_cast<std::uint16_t>(p[0] | (p[1] << 8));
    s.measured = bytesToDeg(p + 2);
    s.target = bytesToDeg(p + 6);
    for (int i = 0; i < 3; ++i) s.glow[i] = static_cast<std::uint16_t>(p[10 + 2 * i] | (p[11 + 2 * i] << 8));
    s.stopped = p[16] == 0;
    s.tick = p[17];
    return s;
}

// ---------- ③ 自动转向：发 20，轮询到"已停稳" ----------
// L 需提供 send(type, payload) 与 recv(ms)。
// 收不到回条（超时/噪声 CRC）会自动重发同一帧，最多 3 次。
template <class L>
std::optional<AimStatus> aimAndWait(L& link, float deg, std::uint8_t& seq,
                                    int maxPolls = 20, int pollMs = 400,
                                    bool verbose = true) {
    deg = wrapDeg(deg);                 // 设备只接受 0..360
    const auto payload = degToBytes(deg);
    AimStatus last;
    for (int i = 0; i < maxPolls; ++i) {
        std::optional<AimStatus> st;
        for (int attempt = 0; attempt < 3 && !st; ++attempt) {          // 噪声重发
            const std::uint8_t s = ++seq;
            if (!link.send(0x20, s, payload)) return std::nullopt;
            const auto f = link.recv(1500);
            if (f && (*f)[4] == s) {
                st = parseAim(*f);
                if (!st && (*f)[3] == 0x80 && f->size() >= 9)   // 设备拒绝了：把状态码说出来
                    std::printf("    [回条] 定向被拒：原接口=%02X 状态码=%02X\n",
                                static_cast<unsigned>((*f)[6]), static_cast<unsigned>((*f)[7]));
            }
        }
        if (!st) return std::nullopt;
        last = *st;
        if (verbose)
            std::printf("    定向 %.1f°：实测 %.1f°%s\n", deg, last.measured,
                        last.turning ? "（转动中）" : "（已停稳）");
        if (!last.turning) return last;
        ::usleep(static_cast<unsigned>(pollMs) * 1000u);   // 等它转
    }
    return last;                                                        // 超轮询次数，返回最后一次
}

// ---------- 顺手的取样 ----------
template <class L>
std::optional<Sample> sampleOnce(L& link, std::uint8_t& seq, int retries = 6) {
    for (int attempt = 0; attempt < retries; ++attempt) {
        const std::uint8_t s = ++seq;
        if (!link.send(0x02, s, {})) return std::nullopt;
        const auto f = link.recv(1500);
        if (f && (*f)[4] == s) {
            if (auto sm = parseSample(*f)) return sm;
        }
        ::usleep(50 * 1000);                     // 撞上噪声帧：稍等再重取
    }
    return std::nullopt;
}

}  // namespace aim
