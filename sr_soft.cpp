// ============================================================================
//  sr_soft.cpp —— 只用声卡的降级版：软件施密特判决的随机共振实验
//
//  与前作 sr_lab.cpp 的区别：
//    sr_lab  用 74HC14 硬件比较器，比较器输出直接录回；
//    sr_soft 没有硬件比较器，把“信号+噪声”从耳机口送出、经一根线回录到麦克风口，
//            再在程序里按 ±阈值做带回差的二值化（软件施密特）。
//
//  接线只需要一根 3.5 mm 公对公音频线：耳机口 → 麦克风口。
//
//  编译：
//      g++ -O2 -std=c++17 sr_soft.cpp -o sr_soft.exe -lwinmm
//
//  用法：
//      sr_soft gain                            测回环增益 k，写入 data/gain.txt
//      sr_soft run --sigmas 0.02,... --reps 3 --dur 20
//      sr_soft selftest                        无硬件自检（仿真，不可作实验数据）
//      sr_soft devices                         列声卡
// ============================================================================

#define NOMINMAX
#include <windows.h>
#include <mmsystem.h>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <string>
#include <vector>

using namespace std;
namespace fs = filesystem;

static const double PI = 3.14159265358979323846;
static const int FS = 48000;
static const double F0 = 10.0;
static const double AMP = 0.15;
static const double THR_V = 0.40;      // 阈值（按声卡输出侧电压计）
static UINT g_devOut = WAVE_MAPPER;
static UINT g_devIn = WAVE_MAPPER;
static DWORD g_bytesRecorded = 0;   // 驱动实际写进缓冲区的字节数，用于诊断

static void warn(const string& s) { cerr << "[错误] " << s << "\n"; }

// ---------------------------------------------------------------- 音频回环
static string mm_err(MMRESULT r) {
    char buf[256] = {0};
    waveOutGetErrorTextA(r, buf, sizeof(buf));
    return string(buf);
}

static bool play_record(const vector<int16_t>& out, vector<int16_t>& in, int fs) {
    WAVEFORMATEX wfx{};
    wfx.wFormatTag = WAVE_FORMAT_PCM;
    wfx.nChannels = 1;
    wfx.nSamplesPerSec = (DWORD)fs;
    wfx.wBitsPerSample = 16;
    wfx.nBlockAlign = 2;
    wfx.nAvgBytesPerSec = (DWORD)fs * 2;

    HANDLE evOut = CreateEventA(nullptr, FALSE, FALSE, nullptr);
    HANDLE evIn = CreateEventA(nullptr, FALSE, FALSE, nullptr);
    HWAVEOUT hwo = nullptr;
    HWAVEIN hwi = nullptr;
    bool ok = true;

    MMRESULT r = waveOutOpen(&hwo, g_devOut, &wfx, (DWORD_PTR)evOut, 0, CALLBACK_EVENT);
    if (r != MMSYSERR_NOERROR) { warn("打不开输出设备：" + mm_err(r)); ok = false; }
    if (ok) {
        r = waveInOpen(&hwi, g_devIn, &wfx, (DWORD_PTR)evIn, 0, CALLBACK_EVENT);
        if (r != MMSYSERR_NOERROR) { warn("打不开输入设备：" + mm_err(r)); ok = false; }
    }
    if (ok) {
        in.assign(out.size(), 0);
        WAVEHDR ho{};
        ho.lpData = (LPSTR)out.data();
        ho.dwBufferLength = (DWORD)(out.size() * 2);
        WAVEHDR hi{};
        hi.lpData = (LPSTR)in.data();
        hi.dwBufferLength = (DWORD)(in.size() * 2);

        if (waveOutPrepareHeader(hwo, &ho, sizeof(ho)) != MMSYSERR_NOERROR) warn("waveOutPrepareHeader 失败");
        if (waveInPrepareHeader(hwi, &hi, sizeof(hi)) != MMSYSERR_NOERROR) warn("waveInPrepareHeader 失败");
        if (waveInAddBuffer(hwi, &hi, sizeof(hi)) != MMSYSERR_NOERROR) warn("waveInAddBuffer 失败（缓冲区可能过大）");
        if (waveInStart(hwi) != MMSYSERR_NOERROR) warn("waveInStart 失败");
        waveOutWrite(hwo, &ho, sizeof(ho));

        DWORD ms = (DWORD)(out.size() / fs * 1000.0) + 20000;
        // 以 WHDR_DONE 为准轮询，不依赖事件——事件可能提前触发，导致拿到空缓冲
        DWORD t0 = GetTickCount();
        while (GetTickCount() - t0 < ms) {
            if ((hi.dwFlags & WHDR_DONE) && (ho.dwFlags & WHDR_DONE)) break;
            Sleep(20);
        }
        g_bytesRecorded = hi.dwBytesRecorded;
        if (!(hi.dwFlags & WHDR_DONE)) { warn("录音未完成（超时）"); ok = false; }

        waveInStop(hwi);
        waveInReset(hwi);
        waveOutReset(hwo);
        waveInUnprepareHeader(hwi, &hi, sizeof(hi));
        waveOutUnprepareHeader(hwo, &ho, sizeof(ho));
    }
    if (hwi) waveInClose(hwi);
    if (hwo) waveOutClose(hwo);
    CloseHandle(evOut);
    CloseHandle(evIn);
    return ok;
}

// ---------------------------------------------------------------- 信号

// 一阶低通：限制噪声带宽。真实接收机的前端一定有带宽上限，
// 否则噪声每时每刻都在穿越阈值，输出会以采样率抖动，谈不上“两态跃迁”。
static vector<double> lowpass(const vector<double>& x, double fc, int fs) {
    vector<double> y(x.size());
    double a = 1.0 - exp(-2.0 * PI * fc / fs);
    double v = x.empty() ? 0.0 : x[0];
    for (size_t i = 0; i < x.size(); ++i) {
        v += a * (x[i] - v);
        y[i] = v;
    }
    return y;
}

// 造波：信号 + 带限噪声。噪声先低通到 fc，再归一化回目标有效值 sigma。
// 这样 sigma 就是“比较器实际看到的噪声有效值”，与阈值可直接比较。
static vector<int16_t> make_wave(double sigma, double dur, int fs = FS,
                                 double f0 = F0, double amp = AMP, unsigned seed = 1,
                                 double fc = 100.0) {
    mt19937 rng(seed);
    normal_distribution<double> gauss(0.0, 1.0);
    size_t n = (size_t)(dur * fs);

    vector<double> noi(n);
    for (size_t i = 0; i < n; ++i) noi[i] = gauss(rng);
    noi = lowpass(noi, fc, fs);
    double s2 = 0;
    for (double v : noi) s2 += v * v;
    s2 = sqrt(s2 / (double)n);
    double scale = (s2 > 1e-12) ? sigma / s2 : 0.0;

    vector<int16_t> out(n);
    for (size_t i = 0; i < n; ++i) {
        double t = (double)i / fs;
        double v = amp * sin(2.0 * PI * f0 * t) + noi[i] * scale;
        if (v > 1.0) v = 1.0;
        if (v < -1.0) v = -1.0;
        out[i] = (int16_t)lround(v * 32767.0);
    }
    return out;
}

// 软件施密特：带回差的二值化，等价于 ±thr 两个门限的硬件比较器
static vector<double> soft_schmitt(const vector<double>& x, double thr) {
    double mean = 0;
    for (double v : x) mean += v;
    mean /= (double)x.size();
    vector<double> y(x.size());
    int st = -1;
    for (size_t i = 0; i < x.size(); ++i) {
        double v = x[i] - mean;             // 先去掉直流，等价于硬件里的偏置中点
        if (st < 0 && v > thr) st = 1;
        else if (st > 0 && v < -thr) st = -1;
        y[i] = st;
    }
    return y;
}

// ---------------------------------------------------------------- 谱与指标
static void fft(vector<complex<double>>& a) {
    size_t n = a.size();
    if (n < 2 || (n & (n - 1)) != 0) { warn("FFT 点数必须是 2 的幂"); return; }
    for (size_t i = 1, j = 0; i < n; ++i) {
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) swap(a[i], a[j]);
    }
    for (size_t len = 2; len <= n; len <<= 1) {
        double ang = -2.0 * PI / (double)len;
        complex<double> wl(cos(ang), sin(ang));
        for (size_t i = 0; i < n; i += len) {
            complex<double> w(1.0, 0.0);
            for (size_t k = 0; k < len / 2; ++k) {
                complex<double> u = a[i + k];
                complex<double> v = a[i + k + len / 2] * w;
                a[i + k] = u + v;
                a[i + k + len / 2] = u - v;
                w *= wl;
            }
        }
    }
}

struct PSD { vector<double> f, p; };

static PSD welch_psd(const vector<double>& x, int fs) {
    int nperseg = 1024;
    long long target = min<long long>(2LL * fs, (long long)x.size());
    while ((long long)nperseg * 2 <= target) nperseg *= 2;
    int step = nperseg / 2;
    vector<double> win(nperseg);
    double wsum = 0;
    for (int i = 0; i < nperseg; ++i) {
        win[i] = 0.5 - 0.5 * cos(2.0 * PI * i / (nperseg - 1));
        wsum += win[i] * win[i];
    }
    int nseg = (int)((x.size() - nperseg) / step) + 1;
    if (nseg < 1) return {};
    vector<double> acc(nperseg / 2 + 1, 0.0);
    vector<complex<double>> buf(nperseg);
    for (int s = 0; s < nseg; ++s) {
        for (int i = 0; i < nperseg; ++i) buf[i] = complex<double>(x[s * step + i] * win[i], 0.0);
        fft(buf);
        for (int k = 0; k <= nperseg / 2; ++k) acc[k] += norm(buf[k]);
    }
    PSD r;
    r.p.resize(nperseg / 2 + 1);
    double normv = (double)nseg * (double)fs * wsum;
    for (int k = 0; k <= nperseg / 2; ++k) {
        double v = acc[k] / normv;
        if (k > 0 && k < nperseg / 2) v *= 2.0;
        r.p[k] = v;
    }
    r.f.resize(nperseg / 2 + 1);
    for (int k = 0; k <= nperseg / 2; ++k) r.f[k] = (double)k * fs / nperseg;
    return r;
}

static double median_of(vector<double> v) {
    if (v.empty()) return 0.0;
    sort(v.begin(), v.end());
    size_t n = v.size();
    return (n % 2) ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
}

static double snr_db(const PSD& s) {
    if (s.p.size() < 3) return NAN;
    double df = s.f[1] - s.f[0];
    double half = max(0.6, 1.2 * df);
    double lo = F0 - half, hi = F0 + half, bandW = 0, ps = 0;
    vector<double> bg;
    for (size_t k = 0; k < s.f.size(); ++k) {
        double f = s.f[k];
        if (f >= lo && f <= hi) { ps += s.p[k] * df; bandW += df; }
        else if (f >= 4.0 && f <= 24.0 && fabs(f - F0) > 2.0 * df) bg.push_back(s.p[k]);
    }
    if (ps <= 0 || bandW <= 0 || bg.empty()) return NAN;
    double pb = median_of(bg) * bandW;
    if (pb <= 0) return NAN;
    return 10.0 * log10(ps / pb);
}

struct Metrics { double snr = NAN, rate = NAN, dwell = NAN; };

static Metrics metric(const vector<double>& x, int fs) {
    Metrics m;
    if (x.size() < 4096) return m;
    PSD psd = welch_psd(x, fs);
    if (psd.p.empty()) return m;
    m.snr = snr_db(psd);
    size_t cnt = 0;
    for (size_t i = 1; i < x.size(); ++i) cnt += (x[i] != x[i - 1]);
    m.rate = (double)cnt / ((double)x.size() / fs);
    vector<double> d;
    size_t last = 0; bool started = false;
    for (size_t i = 1; i < x.size(); ++i) {
        if (x[i] != x[i - 1]) {
            if (started) d.push_back((double)(i - last) / fs);
            last = i; started = true;
        }
    }
    if (!d.empty()) m.dwell = median_of(d);
    return m;
}

// ---------------------------------------------------------------- 增益标定
static double load_gain() {
    ifstream f("data/gain.txt");
    double k = 1.0;
    if (f >> k && k > 0) return k;
    return 1.0;
}

static int cmd_gain(double amp, double dur) {
    fs::create_directories("data");
    auto w = make_wave(0.0, dur, FS, F0, amp, 7);
    vector<int16_t> rec;
    cout << "播放 " << amp << " V 正弦 " << dur << " s，回环录音 ……\n";
    if (!play_record(w, rec, FS)) return 1;

    double sum = 0, peak = 0;
    int clipped = 0;
    for (size_t i = 0; i < rec.size(); ++i) {
        double v = rec[i] / 32768.0;
        sum += v * v;
        peak = max(peak, fabs(v));
        if (fabs(v) > 0.98) ++clipped;
    }
    double rms = sqrt(sum / (double)rec.size());
    double k = rms * sqrt(2.0) / amp;
    cout << fixed << setprecision(3);
    cout << "回录有效值 " << rms << "，折算峰值 " << (rms * sqrt(2.0)) << " V\n";
    cout << "回环增益 k = " << k << "（回录幅度 ÷ 播放幅度）\n";
    cout << "削顶样本 " << clipped << " 个" << (clipped > 0 ? "  ← 请调低系统音量重测" : "") << "\n";

    ofstream f("data/gain.txt");
    f << setprecision(4) << k;
    cout << "已写入 data/gain.txt。之后的阈值会自动乘上这个系数。\n";
    return clipped > 0 ? 1 : 0;
}

// ---------------------------------------------------------------- 扫描
static vector<double> parse_list(const string& s) {
    vector<double> v;
    string cur;
    for (char c : s + ",") {
        if (c == ',') { if (!cur.empty()) { v.push_back(atof(cur.c_str())); cur.clear(); } }
        else cur += c;
    }
    return v;
}

static int cmd_run(const string& sigmas, int reps, double dur, double thr, double gain,
                   const string& out, double fc) {
    auto list = parse_list(sigmas);
    if (list.empty()) { warn("--sigmas 空"); return 1; }
    fs::create_directories("data");
    cout << fixed << setprecision(2);
    cout << "阈值 " << thr << " V（回录侧 " << (thr * gain) << "），前置低通 " << fc << " Hz\n";
    cout << "扫描 " << list.size() << " 档 × " << reps << " 次 × " << setprecision(0) << dur
         << " s ≈ " << setprecision(1) << (list.size() * reps * dur / 60.0) << " 分钟\n";

    ofstream f(out);
    if (!f) { warn("写不了 " + out); return 1; }
    f << "sigma,rep,snr_db,rate_hz,dwell_med_s\n";

    for (double sg : list) {
        for (int r = 1; r <= reps; ++r) {
            auto w = make_wave(sg, dur, FS, F0, AMP, 1000 * r + (unsigned)(sg * 1000));
            vector<int16_t> rec;
            if (!play_record(w, rec, FS)) return 1;
            vector<double> x(rec.size());
            for (size_t i = 0; i < rec.size(); ++i) x[i] = rec[i] / 32768.0;
            auto xf = lowpass(x, fc, FS);   // 再滤一次：去掉麦克风自身的宽带底噪
            auto y = soft_schmitt(xf, thr * gain);
            Metrics m = metric(y, FS);
            cout << "  sigma=" << setprecision(3) << sg << "  SNR=" << setprecision(1)
                 << setw(6) << m.snr << " dB  rate=" << setw(6) << m.rate << " /s\n";
            f << fixed << setprecision(3) << sg << "," << r << ","
              << setprecision(2) << m.snr << "," << m.rate << ","
              << setprecision(5) << m.dwell << "\n";
        }
    }
    cout << "已写 " << out << "\n";
    return 0;
}

// ---------------------------------------------------------------- 自检（纯仿真）
static int cmd_selftest() {
    cout << "== 自检：这是仿真数据，只能验证程序，不能当实验结果 ==\n";
    for (double sg : {0.05, 0.12, 0.18, 0.24, 0.30, 0.38, 0.48, 0.60}) {
        auto w = make_wave(sg, 20.0, FS, F0, AMP, 7);
        vector<double> x(w.size());
        for (size_t i = 0; i < w.size(); ++i) x[i] = w[i] / 32768.0;
        auto y = soft_schmitt(x, THR_V);
        Metrics m = metric(y, FS);
        cout << "  sigma=" << fixed << setprecision(2) << sg
             << "  SNR=" << setprecision(1) << setw(6) << m.snr
             << " dB  rate=" << setw(6) << m.rate << " /s\n";
    }
    cout << "如果 SNR 先升后降、峰值附近 rate≈20 /s，说明整条链路（含软件判决）正常。\n";
    return 0;
}

static int cmd_devices() {
    UINT nOut = waveOutGetNumDevs();
    cout << "输出设备：\n";
    for (UINT i = 0; i < nOut; ++i) {
        WAVEOUTCAPSA c{};
        if (waveOutGetDevCapsA(i, &c, sizeof(c)) == MMSYSERR_NOERROR)
            cout << "  " << i << "  " << c.szPname << "\n";
    }
    UINT nIn = waveInGetNumDevs();
    cout << "输入设备：\n";
    for (UINT i = 0; i < nIn; ++i) {
        WAVEINCAPSA c{};
        if (waveInGetDevCapsA(i, &c, sizeof(c)) == MMSYSERR_NOERROR)
            cout << "  " << i << "  " << c.szPname << "\n";
    }
    return 0;
}

// ---------------------------------------------------------------- 诊断
// Windows 的 A 版接口返回 GBK，控制台是 UTF-8，需要转一次，否则设备名是乱码
static string ansi_to_utf8(const char* s) {
    int wn = MultiByteToWideChar(CP_ACP, 0, s, -1, nullptr, 0);
    if (wn <= 0) return string(s);
    vector<wchar_t> ws(wn);
    MultiByteToWideChar(CP_ACP, 0, s, -1, ws.data(), wn);
    int un = WideCharToMultiByte(CP_UTF8, 0, ws.data(), -1, nullptr, 0, nullptr, nullptr);
    if (un <= 0) return string(s);
    vector<char> out(un);
    WideCharToMultiByte(CP_UTF8, 0, ws.data(), -1, out.data(), un, nullptr, nullptr);
    return string(out.data());
}

static int cmd_probe(double dur) {
    vector<int16_t> w((size_t)(dur * FS), 0);      // 播放静音，只测录音链路
    vector<int16_t> rec;

    WAVEINCAPSA c{};
    if (waveInGetDevCapsA(g_devIn, &c, sizeof(c)) == MMSYSERR_NOERROR)
        cout << "输入设备编号 " << (int)g_devIn << "：" << ansi_to_utf8(c.szPname)
             << "（声道 " << c.wChannels << "）\n";
    else
        cout << "输入设备编号 " << (int)g_devIn << "：取不到名字\n";

    cout << "录 " << dur << " 秒，请对着麦克风说话或敲桌子 ……\n";
    if (!play_record(w, rec, FS)) { warn("录音失败"); return 1; }

    double mn = 1e9, mx = -1e9, s2 = 0;
    size_t nz = 0;
    for (size_t i = 0; i < rec.size(); ++i) {
        double v = rec[i] / 32768.0;
        mn = min(mn, v); mx = max(mx, v);
        s2 += v * v;
        if (rec[i] != 0) ++nz;
    }
    cout << fixed << setprecision(4);
    cout << "样本总数 " << rec.size() << "，非零样本 " << nz << "\n";
    cout << "驱动实际写入字节数 " << g_bytesRecorded
         << "（应为 " << rec.size() * 2 << "）\n";
    cout << "最小值 " << mn << "   最大值 " << mx
         << "   有效值 " << sqrt(s2 / (double)max<size_t>(1, rec.size())) << "\n";
    cout << "前 8 个原始采样：";
    for (size_t i = 0; i < 8 && i < rec.size(); ++i) cout << rec[i] << " ";
    cout << "\n";
    if (nz == 0)
        cout << "→ 全 0：设备在输出静音（被静音/被隐私挡/线没接到麦克风触点）\n";
    else if (mx < 0.02)
        cout << "→ 有信号但极小，麦克风增益过低或线没插到底\n";
    return 0;
}

int main(int argc, char** argv) {
    ios::sync_with_stdio(false);
    cin.tie(nullptr);
    SetConsoleOutputCP(CP_UTF8);

    if (argc < 2) {
        cout << "用法：sr_soft <gain|run|selftest|devices> [选项]\n";
        return 1;
    }
    string cmd = argv[1];
    string sigmas, out = "soft_results.csv";
    double dur = 20.0, thr = THR_V, gain = load_gain(), amp = AMP, fc = 100.0;
    int reps = 3;

    for (int i = 2; i < argc; ++i) {
        string a = argv[i];
        auto next = [&](double def) -> double {
            if (i + 1 < argc) return atof(argv[++i]);
            return def;
        };
        if (a == "--sigmas" && i + 1 < argc) sigmas = argv[++i];
        else if (a == "--reps") reps = (int)next(reps);
        else if (a == "--dur") dur = next(dur);
        else if (a == "--thr") thr = next(thr);
        else if (a == "--gain") gain = next(gain);
        else if (a == "--amp") amp = next(amp);
        else if (a == "--fc") fc = next(fc);
        else if (a == "--out" && i + 1 < argc) out = argv[++i];
        else if (a == "--dev-out") g_devOut = (UINT)next(-1.0);
        else if (a == "--dev-in") g_devIn = (UINT)next(-1.0);
        else { warn("不认识的参数：" + a); return 1; }
    }

    if (cmd == "devices")  return cmd_devices();
    if (cmd == "probe")    return cmd_probe(min(dur, 3.0));
    if (cmd == "selftest") return cmd_selftest();
    if (cmd == "gain")     return cmd_gain(amp, min(dur, 5.0));
    if (cmd == "run")      return cmd_run(sigmas, reps, dur, thr, gain, out, fc);

    warn("未知命令：" + cmd);
    return 1;
}
