#ifdef _WIN32

#ifndef WIN32_LEAN_AND_MEAN
#  define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#  define NOMINMAX
#endif
#include <windows.h>
#include <objbase.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#define UASIO_API __declspec(dllexport)

typedef void (*uasio_cb_t)(const float* in_interleaved, float* out_interleaved,
                           int num_frames, void* user_data);

/* ============================================================================
 * Minimal Self-Contained Steinberg ASIO 2.3 x64 COM ABI Definition
 * ============================================================================ */
#pragma pack(push, 4)

typedef long ASIOBool;
typedef long ASIOError;
typedef double ASIOSampleRate;
typedef long ASIOSampleType;

enum {
    ASE_OK               = 0,
    ASE_SUCCESS          = 0x3F4847A0,
    ASE_NotPresent       = -1000,
    ASE_HWMalfunction    = -999,
    ASE_InvalidParameter = -998,
    ASE_InvalidMode      = -997,
    ASE_SPNotAdvancing   = -996,
    ASE_NoClock          = -995,
    ASE_NoMemory         = -994
};

enum {
    ASIOSTInt16MSB   = 0,
    ASIOSTInt24MSB   = 1,
    ASIOSTInt32MSB   = 2,
    ASIOSTFloat32MSB = 3,
    ASIOSTFloat64MSB = 4,
    ASIOSTInt32MSB16 = 8,
    ASIOSTInt32MSB18 = 9,
    ASIOSTInt32MSB20 = 10,
    ASIOSTInt32MSB24 = 11,
    ASIOSTInt16LSB   = 16,
    ASIOSTInt24LSB   = 17,
    ASIOSTInt32LSB   = 18,
    ASIOSTFloat32LSB = 19,
    ASIOSTFloat64LSB = 20,
    ASIOSTInt32LSB16 = 24,
    ASIOSTInt32LSB18 = 25,
    ASIOSTInt32LSB20 = 26,
    ASIOSTInt32LSB24 = 27
};

struct ASIOSamples { unsigned long hi; unsigned long lo; };
struct ASIOTimeStamp { unsigned long hi; unsigned long lo; };

struct ASIOChannelInfo {
    long channel;
    ASIOBool isInput;
    ASIOBool isActive;
    long channelGroup;
    ASIOSampleType type;
    char name[32];
};

struct ASIOBufferInfo {
    ASIOBool isInput;
    long channelNum;
    void* buffers[2];
};

struct ASIOTimeInfo {
    double speed;
    ASIOTimeStamp systemTime;
    ASIOSampleRate sampleRate;
    unsigned long flags;
    char reserved[12];
};

struct ASIOTimeCode {
    double speed;
    ASIOSamples timeCodeSamples;
    unsigned long flags;
    char future[64];
};

struct ASIOTime {
    long reserved[4];
    ASIOTimeInfo timeInfo;
    ASIOTimeCode timeCode;
};

struct ASIOCallbacks {
    void (*bufferSwitch)(long doubleBufferIndex, ASIOBool directProcess);
    void (*sampleRateDidChange)(ASIOSampleRate sRate);
    long (*asioMessage)(long selector, long value, void* message, double* opt);
    ASIOTime* (*bufferSwitchTimeInfo)(ASIOTime* params, long doubleBufferIndex, ASIOBool directProcess);
};

struct IASIO : public IUnknown {
    virtual ASIOBool init(void* sysHandle) = 0;
    virtual void getDriverName(char* name) = 0;
    virtual long getDriverVersion() = 0;
    virtual void getErrorMessage(char* string) = 0;
    virtual ASIOError start() = 0;
    virtual ASIOError stop() = 0;
    virtual ASIOError getChannels(long* numInputChannels, long* numOutputChannels) = 0;
    virtual ASIOError getLatencies(long* inputLatency, long* outputLatency) = 0;
    virtual ASIOError getBufferSize(long* minSize, long* maxSize, long* preferredSize, long* granularity) = 0;
    virtual ASIOError canSampleRate(ASIOSampleRate sampleRate) = 0;
    virtual ASIOError getSampleRate(ASIOSampleRate* sampleRate) = 0;
    virtual ASIOError setSampleRate(ASIOSampleRate sampleRate) = 0;
    virtual ASIOError getClockSources(void* clocks, long* numSources) = 0;
    virtual ASIOError setClockSource(long reference) = 0;
    virtual ASIOError getSamplePosition(ASIOSamples* sPos, ASIOTimeStamp* tStamp) = 0;
    virtual ASIOError getChannelInfo(ASIOChannelInfo* info) = 0;
    virtual ASIOError createBuffers(ASIOBufferInfo* bufferInfos, long numChannels,
                                    long bufferSize, ASIOCallbacks* callbacks) = 0;
    virtual ASIOError disposeBuffers() = 0;
    virtual ASIOError controlPanel() = 0;
    virtual ASIOError future(long selector, void* opt) = 0;
    virtual ASIOError outputReady() = 0;
};

#pragma pack(pop)

namespace {

struct AsioDriverEntry {
    std::string name;
    std::string clsid_str;
    CLSID clsid{};
};

static void copy_cstr(char* dst, int dst_len, const std::string& src) {
    if (!dst || dst_len <= 0) return;
    size_t n = std::min(src.size(), static_cast<size_t>(dst_len - 1));
    if (n > 0) std::memcpy(dst, src.data(), n);
    dst[n] = '\0';
}

static bool has_valid_x64_inproc(const std::string& clsid_str) {
    std::string key_path = "CLSID\\" + clsid_str + "\\InprocServer32";
    HKEY hKey = nullptr;
    if (RegOpenKeyExA(HKEY_CLASSES_ROOT, key_path.c_str(), 0, KEY_READ | KEY_WOW64_64KEY, &hKey) != ERROR_SUCCESS) {
        return false;
    }
    char dll_path[MAX_PATH] = {};
    DWORD sz = sizeof(dll_path);
    DWORD type = 0;
    LONG rc = RegQueryValueExA(hKey, nullptr, nullptr, &type, reinterpret_cast<LPBYTE>(dll_path), &sz);
    RegCloseKey(hKey);
    if (rc != ERROR_SUCCESS || dll_path[0] == '\0') return false;
    DWORD attr = GetFileAttributesA(dll_path);
    return (attr != INVALID_FILE_ATTRIBUTES) && !(attr & FILE_ATTRIBUTE_DIRECTORY);
}

static std::vector<AsioDriverEntry> enumerate_drivers() {
    std::vector<AsioDriverEntry> out;
    HKEY hAsio = nullptr;
    if (RegOpenKeyExA(HKEY_LOCAL_MACHINE, "SOFTWARE\\ASIO", 0, KEY_READ | KEY_WOW64_64KEY, &hAsio) != ERROR_SUCCESS) {
        return out;
    }
    char sub[256];
    for (DWORD i = 0; ; i++) {
        DWORD sub_len = sizeof(sub);
        if (RegEnumKeyExA(hAsio, i, sub, &sub_len, nullptr, nullptr, nullptr, nullptr) != ERROR_SUCCESS) {
            break;
        }
        HKEY hDrv = nullptr;
        if (RegOpenKeyExA(hAsio, sub, 0, KEY_READ | KEY_WOW64_64KEY, &hDrv) == ERROR_SUCCESS) {
            char clsid_buf[128] = {};
            DWORD cb = sizeof(clsid_buf);
            if (RegQueryValueExA(hDrv, "CLSID", nullptr, nullptr, reinterpret_cast<LPBYTE>(clsid_buf), &cb) == ERROR_SUCCESS) {
                wchar_t wclsid[128] = {};
                MultiByteToWideChar(CP_UTF8, 0, clsid_buf, -1, wclsid, 128);
                CLSID clsid{};
                if (SUCCEEDED(CLSIDFromString(wclsid, &clsid)) && has_valid_x64_inproc(clsid_buf)) {
                    AsioDriverEntry e;
                    e.name = sub;
                    e.clsid_str = clsid_buf;
                    e.clsid = clsid;
                    out.push_back(std::move(e));
                }
            }
            RegCloseKey(hDrv);
        }
    }
    RegCloseKey(hAsio);
    return out;
}

static int pick_driver_index(const std::vector<AsioDriverEntry>& drivers, const std::string& requested) {
    if (drivers.empty()) return -1;
    if (!requested.empty()) {
        for (size_t i = 0; i < drivers.size(); i++) {
            if (_stricmp(drivers[i].name.c_str(), requested.c_str()) == 0 ||
                drivers[i].name.find(requested) != std::string::npos) {
                return static_cast<int>(i);
            }
        }
    }
    for (size_t i = 0; i < drivers.size(); i++) {
        std::string lo = drivers[i].name;
        std::transform(lo.begin(), lo.end(), lo.begin(), ::tolower);
        if (lo.find("behringer") != std::string::npos) return static_cast<int>(i);
    }
    return 0;
}

static float read_sample(const void* buf, int idx, ASIOSampleType type) {
    switch (type) {
        case ASIOSTInt16LSB:
            return static_cast<float>(reinterpret_cast<const int16_t*>(buf)[idx]) * (1.0f / 32768.0f);
        case ASIOSTInt24LSB: {
            const uint8_t* p = reinterpret_cast<const uint8_t*>(buf) + idx * 3;
            int32_t v = (static_cast<int32_t>(p[0]) << 8)
                      | (static_cast<int32_t>(p[1]) << 16)
                      | (static_cast<int32_t>(p[2]) << 24);
            return static_cast<float>(v >> 8) * (1.0f / 8388608.0f);
        }
        case ASIOSTInt32LSB:
            return static_cast<float>(static_cast<double>(reinterpret_cast<const int32_t*>(buf)[idx]) * (1.0 / 2147483648.0));
        case ASIOSTInt32LSB16:
            return static_cast<float>(reinterpret_cast<const int32_t*>(buf)[idx] & 0xFFFF) * (1.0f / 32768.0f);
        case ASIOSTInt32LSB24: {
            int32_t v = (reinterpret_cast<const int32_t*>(buf)[idx] << 8) >> 8;
            return static_cast<float>(v) * (1.0f / 8388608.0f);
        }
        case ASIOSTFloat32LSB:
            return reinterpret_cast<const float*>(buf)[idx];
        case ASIOSTFloat64LSB:
            return static_cast<float>(reinterpret_cast<const double*>(buf)[idx]);
        default:
            return 0.0f;
    }
}

static void write_sample(void* buf, int idx, float s, ASIOSampleType type) {
    if (!std::isfinite(s)) s = 0.0f;
    if (s > 1.0f) s = 1.0f;
    if (s < -1.0f) s = -1.0f;
    switch (type) {
        case ASIOSTInt16LSB: {
            int32_t v = static_cast<int32_t>(s * 32767.0f);
            reinterpret_cast<int16_t*>(buf)[idx] = static_cast<int16_t>(std::max(-32768, std::min(32767, v)));
            break;
        }
        case ASIOSTInt24LSB: {
            uint8_t* p = reinterpret_cast<uint8_t*>(buf) + idx * 3;
            int32_t v = std::max(-8388608, std::min(8388607, static_cast<int32_t>(s * 8388607.0f)));
            p[0] = static_cast<uint8_t>(v & 0xFF);
            p[1] = static_cast<uint8_t>((v >> 8) & 0xFF);
            p[2] = static_cast<uint8_t>((v >> 16) & 0xFF);
            break;
        }
        case ASIOSTInt32LSB: {
            double v = std::max(-2147483648.0, std::min(2147483647.0, static_cast<double>(s) * 2147483647.0));
            reinterpret_cast<int32_t*>(buf)[idx] = static_cast<int32_t>(v);
            break;
        }
        case ASIOSTInt32LSB16:
            reinterpret_cast<int32_t*>(buf)[idx] = std::max(-32768, std::min(32767, static_cast<int32_t>(s * 32767.0f)));
            break;
        case ASIOSTInt32LSB24:
            reinterpret_cast<int32_t*>(buf)[idx] = std::max(-8388608, std::min(8388607, static_cast<int32_t>(s * 8388607.0f)));
            break;
        case ASIOSTFloat32LSB:
            reinterpret_cast<float*>(buf)[idx] = s;
            break;
        case ASIOSTFloat64LSB:
            reinterpret_cast<double*>(buf)[idx] = static_cast<double>(s);
            break;
        default:
            break;
    }
}

enum {
    WM_UASIO_OPEN_CP = WM_APP + 201,
    WM_UASIO_STOP    = WM_APP + 202
};

struct UAsioState {
    std::mutex api_mtx;
    std::thread worker;
    std::atomic<bool> running{false};
    std::atomic<bool> init_done{false};
    std::atomic<bool> init_ok{false};
    std::atomic<DWORD> thread_id{0};
    std::string init_error;

    std::thread cp_worker;
    std::atomic<DWORD> cp_thread_id{0};
    std::atomic<bool> cp_done{false};
    std::atomic<bool> cp_ok{false};
    std::string cp_error;

    IASIO* driver = nullptr;
    HWND hwnd = nullptr;
    uasio_cb_t cb = nullptr;
    void* user_data = nullptr;

    std::string active_name;
    double sample_rate = 48000.0;
    long buf_size = 128;
    long in_latency = 0;
    long out_latency = 0;
    long num_in_ch = 0;
    long num_out_ch = 0;
    long used_in_ch = 0;
    long used_out_ch = 0;
    bool supports_output_ready = false;

    std::vector<ASIOBufferInfo> buf_infos;
    std::vector<ASIOSampleType> in_types;
    std::vector<ASIOSampleType> out_types;
    std::vector<float> in_interleaved;
    std::vector<float> out_interleaved;

    std::atomic<int> input_mode{0}; /* 0=Auto, 1=IN1, 2=IN2, 3=Stereo */
    float auto_l_env = 0.0f;
    float auto_r_env = 0.0f;

    std::atomic<float> pk_in_l{0.0f};
    std::atomic<float> pk_in_r{0.0f};
    std::atomic<float> pk_out_l{0.0f};
    std::atomic<float> pk_out_r{0.0f};
};

static UAsioState g_u;

static void update_peak(std::atomic<float>& dst, float v) {
    float cur = dst.load(std::memory_order_relaxed);
    dst.store((v > cur) ? v : (cur * 0.88f), std::memory_order_relaxed);
}

static void on_buffer_switch(long db_idx, ASIOBool /*directProcess*/) {
    if (!g_u.running.load(std::memory_order_relaxed)) return;

    const long n = g_u.buf_size;
    const long n_in = g_u.used_in_ch;
    const long n_out = g_u.used_out_ch;
    float* in_dst = g_u.in_interleaved.data();
    float* out_src = g_u.out_interleaved.data();

    if (n_in >= 1) {
        const void* b0 = g_u.buf_infos[0].buffers[db_idx];
        const ASIOSampleType t0 = g_u.in_types[0];
        const void* b1 = (n_in >= 2) ? g_u.buf_infos[1].buffers[db_idx] : nullptr;
        const ASIOSampleType t1 = (n_in >= 2) ? g_u.in_types[1] : t0;
        const int mode = g_u.input_mode.load(std::memory_order_relaxed);

        float max_l = 0.0f, max_r = 0.0f;
        for (long i = 0; i < n; i++) {
            float l = read_sample(b0, i, t0);
            float r = b1 ? read_sample(b1, i, t1) : l;
            if (mode == 1) r = l;
            else if (mode == 2) l = r;
            else if (mode == 0) {
                float al = std::fabs(l), ar = std::fabs(r);
                if (al > max_l) max_l = al;
                if (ar > max_r) max_r = ar;
            }
            in_dst[i * 2] = l;
            in_dst[i * 2 + 1] = r;
        }
        if (mode == 0 && b1) {
            g_u.auto_l_env = std::max(max_l, g_u.auto_l_env * 0.995f);
            g_u.auto_r_env = std::max(max_r, g_u.auto_r_env * 0.995f);
            if (g_u.auto_l_env >= 1e-4f && g_u.auto_r_env < 1e-4f) {
                for (long i = 0; i < n; i++) in_dst[i * 2 + 1] = in_dst[i * 2];
            } else if (g_u.auto_r_env >= 1e-4f && g_u.auto_l_env < 1e-4f) {
                for (long i = 0; i < n; i++) in_dst[i * 2] = in_dst[i * 2 + 1];
            }
        }
    } else {
        std::memset(in_dst, 0, static_cast<size_t>(n) * 2 * sizeof(float));
    }

    if (g_u.cb) {
        g_u.cb(in_dst, out_src, static_cast<int>(n), g_u.user_data);
    } else {
        std::memcpy(out_src, in_dst, static_cast<size_t>(n) * 2 * sizeof(float));
    }

    float pil = 0.0f, pir = 0.0f, pol = 0.0f, por = 0.0f;
    void* ob0 = (n_out >= 1) ? g_u.buf_infos[n_in].buffers[db_idx] : nullptr;
    void* ob1 = (n_out >= 2) ? g_u.buf_infos[n_in + 1].buffers[db_idx] : nullptr;
    const ASIOSampleType ot0 = (n_out >= 1) ? g_u.out_types[0] : ASIOSTInt16LSB;
    const ASIOSampleType ot1 = (n_out >= 2) ? g_u.out_types[1] : ot0;

    for (long i = 0; i < n; i++) {
        float il = in_dst[i * 2], ir = in_dst[i * 2 + 1];
        float ol = out_src[i * 2], or_ = out_src[i * 2 + 1];
        if (ob0) write_sample(ob0, i, ol, ot0);
        if (ob1) write_sample(ob1, i, or_, ot1);
        pil = std::max(pil, std::fabs(il));
        pir = std::max(pir, std::fabs(ir));
        pol = std::max(pol, std::fabs(ol));
        por = std::max(por, std::fabs(or_));
    }
    update_peak(g_u.pk_in_l, pil);
    update_peak(g_u.pk_in_r, pir);
    update_peak(g_u.pk_out_l, pol);
    update_peak(g_u.pk_out_r, por);

    if (g_u.supports_output_ready && g_u.driver) {
        g_u.driver->outputReady();
    }
}

static void on_sr_changed(ASIOSampleRate sRate) {
    if (sRate > 8000.0) g_u.sample_rate = sRate;
}

static long on_asio_message(long selector, long value, void*, double*) {
    switch (selector) {
        case 1: return (value == 2 || value == 3 || value == 4 || value == 7) ? 1 : 0;
        case 2: return 2;
        case 3: return 1;
        default: return 0;
    }
}

static ASIOTime* on_buffer_switch_time(ASIOTime* params, long db_idx, ASIOBool directProcess) {
    on_buffer_switch(db_idx, directProcess);
    return params;
}

static ASIOCallbacks g_callbacks = {
    on_buffer_switch,
    on_sr_changed,
    on_asio_message,
    on_buffer_switch_time
};

static void worker_main(std::string requested_name, int input_mode, uasio_cb_t cb, void* user_data) {
    HRESULT hr = CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED);
    const bool com_ok = SUCCEEDED(hr);
    g_u.thread_id.store(GetCurrentThreadId());

    auto fail = [&](const std::string& msg) {
        g_u.init_error = msg;
        g_u.init_ok.store(false);
        g_u.init_done.store(true);
        if (g_u.driver) { g_u.driver->Release(); g_u.driver = nullptr; }
        if (g_u.hwnd) { DestroyWindow(g_u.hwnd); g_u.hwnd = nullptr; }
        g_u.thread_id.store(0);
        if (com_ok) CoUninitialize();
    };

    auto drivers = enumerate_drivers();
    int chosen = pick_driver_index(drivers, requested_name);
    if (chosen < 0) { fail("No 64-bit ASIO drivers installed"); return; }

    const AsioDriverEntry& entry = drivers[chosen];
    g_u.active_name = entry.name;
    g_u.cb = cb;
    g_u.user_data = user_data;
    g_u.input_mode.store(std::max(0, std::min(3, input_mode)));

    g_u.hwnd = CreateWindowExA(0, "STATIC", "UniversalASIO", 0, 0, 0, 0, 0, HWND_MESSAGE, nullptr, GetModuleHandleA(nullptr), nullptr);
    IASIO* drv = nullptr;
    hr = CoCreateInstance(entry.clsid, nullptr, CLSCTX_INPROC_SERVER, entry.clsid, reinterpret_cast<void**>(&drv));
    if (FAILED(hr) || !drv) {
        char buf[160];
        std::snprintf(buf, sizeof(buf), "CoCreateInstance(%s) failed: 0x%08lX", entry.name.c_str(), static_cast<unsigned long>(hr));
        fail(buf);
        return;
    }
    g_u.driver = drv;

    if (!drv->init(g_u.hwnd)) {
        char emsg[256] = {};
        drv->getErrorMessage(emsg);
        fail(std::string("ASIO init failed (") + entry.name + "): " + (emsg[0] ? emsg : "device not connected or busy"));
        return;
    }

    long in_ch = 0, out_ch = 0;
    if (drv->getChannels(&in_ch, &out_ch) != ASE_OK || out_ch < 1) {
        fail("ASIO getChannels failed or no output channels");
        return;
    }
    g_u.num_in_ch = in_ch;
    g_u.num_out_ch = out_ch;
    g_u.used_in_ch = std::min(2L, in_ch);
    g_u.used_out_ch = std::min(2L, out_ch);

    long min_sz = 0, max_sz = 0, pref_sz = 128, gran = 0;
    if (drv->getBufferSize(&min_sz, &max_sz, &pref_sz, &gran) != ASE_OK || pref_sz <= 0) {
        fail("ASIO getBufferSize failed");
        return;
    }
    g_u.buf_size = pref_sz;

    ASIOSampleRate cur_sr = 0.0;
    drv->getSampleRate(&cur_sr);
    if (cur_sr != 48000.0 && drv->canSampleRate(48000.0) == ASE_OK) {
        if (drv->setSampleRate(48000.0) == ASE_OK) cur_sr = 48000.0;
    }
    if (cur_sr < 8000.0) {
        if (drv->canSampleRate(44100.0) == ASE_OK && drv->setSampleRate(44100.0) == ASE_OK) cur_sr = 44100.0;
        else cur_sr = 48000.0;
    }
    g_u.sample_rate = cur_sr;

    const long total_ch = g_u.used_in_ch + g_u.used_out_ch;
    g_u.buf_infos.assign(total_ch, ASIOBufferInfo{});
    g_u.in_types.assign(g_u.used_in_ch, ASIOSTInt16LSB);
    g_u.out_types.assign(g_u.used_out_ch, ASIOSTInt16LSB);
    for (long c = 0; c < g_u.used_in_ch; c++) { g_u.buf_infos[c].isInput = 1; g_u.buf_infos[c].channelNum = c; }
    for (long c = 0; c < g_u.used_out_ch; c++) { g_u.buf_infos[g_u.used_in_ch + c].isInput = 0; g_u.buf_infos[g_u.used_in_ch + c].channelNum = c; }

    ASIOError err = drv->createBuffers(g_u.buf_infos.data(), total_ch, g_u.buf_size, &g_callbacks);
    if (err != ASE_OK) {
        char buf[128];
        std::snprintf(buf, sizeof(buf), "ASIO createBuffers failed: %ld", err);
        fail(buf);
        return;
    }
    for (long c = 0; c < g_u.used_in_ch; c++) {
        ASIOChannelInfo ci{}; ci.channel = c; ci.isInput = 1;
        if (drv->getChannelInfo(&ci) == ASE_OK) g_u.in_types[c] = ci.type;
    }
    for (long c = 0; c < g_u.used_out_ch; c++) {
        ASIOChannelInfo ci{}; ci.channel = c; ci.isInput = 0;
        if (drv->getChannelInfo(&ci) == ASE_OK) g_u.out_types[c] = ci.type;
    }
    long ilat = 0, olat = 0;
    drv->getLatencies(&ilat, &olat);
    g_u.in_latency = ilat;
    g_u.out_latency = olat;
    g_u.supports_output_ready = (drv->outputReady() == ASE_OK);

    g_u.in_interleaved.assign(static_cast<size_t>(g_u.buf_size) * 2, 0.0f);
    g_u.out_interleaved.assign(static_cast<size_t>(g_u.buf_size) * 2, 0.0f);

    g_u.running.store(true);
    err = drv->start();
    if (err != ASE_OK) {
        g_u.running.store(false);
        drv->disposeBuffers();
        char buf[128];
        std::snprintf(buf, sizeof(buf), "ASIO start failed: %ld", err);
        fail(buf);
        return;
    }

    g_u.init_error.clear();
    g_u.init_ok.store(true);
    g_u.init_done.store(true);

    MSG msg;
    while (GetMessageA(&msg, nullptr, 0, 0) > 0) {
        if (msg.message == WM_UASIO_OPEN_CP) {
            if (g_u.driver) g_u.driver->controlPanel();
        } else if (msg.message == WM_UASIO_STOP) {
            break;
        } else {
            TranslateMessage(&msg);
            DispatchMessageA(&msg);
        }
    }

    g_u.running.store(false);
    if (g_u.driver) {
        g_u.driver->stop();
        g_u.driver->disposeBuffers();
        g_u.driver->Release();
        g_u.driver = nullptr;
    }
    if (g_u.hwnd) { DestroyWindow(g_u.hwnd); g_u.hwnd = nullptr; }
    g_u.thread_id.store(0);
    if (com_ok) CoUninitialize();
}

static void cp_worker_main(std::string requested_name) {
    HRESULT hr = CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED);
    const bool com_ok = SUCCEEDED(hr);
    g_u.cp_thread_id.store(GetCurrentThreadId());

    auto drivers = enumerate_drivers();
    int chosen = pick_driver_index(drivers, requested_name);
    if (chosen < 0) {
        g_u.cp_error = "No 64-bit ASIO drivers installed";
        g_u.cp_ok.store(false);
        g_u.cp_done.store(true);
        g_u.cp_thread_id.store(0);
        if (com_ok) CoUninitialize();
        return;
    }
    const AsioDriverEntry& entry = drivers[chosen];
    HWND hwnd = CreateWindowExA(0, "STATIC", "UniversalASIOCP", 0, 0, 0, 0, 0, HWND_MESSAGE, nullptr, GetModuleHandleA(nullptr), nullptr);
    IASIO* drv = nullptr;
    hr = CoCreateInstance(entry.clsid, nullptr, CLSCTX_INPROC_SERVER, entry.clsid, reinterpret_cast<void**>(&drv));
    if (FAILED(hr) || !drv || !drv->init(hwnd)) {
        char emsg[256] = {};
        if (drv) { drv->getErrorMessage(emsg); drv->Release(); }
        if (hwnd) DestroyWindow(hwnd);
        g_u.cp_error = emsg[0] ? emsg : ("Failed to init " + entry.name);
        g_u.cp_ok.store(false);
        g_u.cp_done.store(true);
        g_u.cp_thread_id.store(0);
        if (com_ok) CoUninitialize();
        return;
    }

    ASIOError rc = drv->controlPanel();
    g_u.cp_ok.store(rc == ASE_OK || rc == ASE_SUCCESS);
    if (!g_u.cp_ok.load()) g_u.cp_error = "controlPanel() returned error";
    g_u.cp_done.store(true);

    /* Keep COM STA alive for non-blocking driver control panels until stopped or replaced */
    MSG msg;
    while (GetMessageA(&msg, nullptr, 0, 0) > 0) {
        if (msg.message == WM_UASIO_STOP) break;
        TranslateMessage(&msg);
        DispatchMessageA(&msg);
    }

    drv->Release();
    if (hwnd) DestroyWindow(hwnd);
    g_u.cp_thread_id.store(0);
    if (com_ok) CoUninitialize();
}

static void stop_cp_worker_locked() {
    if (g_u.cp_worker.joinable()) {
        DWORD tid = g_u.cp_thread_id.load();
        if (tid) PostThreadMessageA(tid, WM_UASIO_STOP, 0, 0);
        g_u.cp_worker.join();
    }
}

} /* anonymous namespace */

extern "C" {

UASIO_API int uasio_get_driver_count(void) {
    return static_cast<int>(enumerate_drivers().size());
}

UASIO_API int uasio_get_driver_name(int idx, char* buf, int buf_len) {
    auto drvs = enumerate_drivers();
    if (idx < 0 || idx >= static_cast<int>(drvs.size())) return 0;
    copy_cstr(buf, buf_len, drvs[idx].name);
    return 1;
}

UASIO_API int uasio_start(const char* driver_name, int input_mode,
                          uasio_cb_t cb, void* user_data,
                          char* err_buf, int err_len) {
    std::lock_guard<std::mutex> lk(g_u.api_mtx);
    stop_cp_worker_locked();
    if (g_u.worker.joinable()) {
        DWORD tid = g_u.thread_id.load();
        if (tid) PostThreadMessageA(tid, WM_UASIO_STOP, 0, 0);
        g_u.worker.join();
    }
    g_u.init_done.store(false);
    g_u.init_ok.store(false);
    g_u.init_error.clear();

    std::string req = driver_name ? driver_name : "";
    g_u.worker = std::thread(worker_main, req, input_mode, cb, user_data);
    while (!g_u.init_done.load()) Sleep(5);

    if (!g_u.init_ok.load()) {
        if (g_u.worker.joinable()) g_u.worker.join();
        copy_cstr(err_buf, err_len, g_u.init_error);
        return 0;
    }
    copy_cstr(err_buf, err_len, "");
    return 1;
}

UASIO_API void uasio_stop(void) {
    std::lock_guard<std::mutex> lk(g_u.api_mtx);
    if (g_u.worker.joinable()) {
        DWORD tid = g_u.thread_id.load();
        if (tid) PostThreadMessageA(tid, WM_UASIO_STOP, 0, 0);
        else g_u.running.store(false);
        g_u.worker.join();
    }
    stop_cp_worker_locked();
}

UASIO_API int uasio_is_running(void) {
    return g_u.running.load() ? 1 : 0;
}

UASIO_API int uasio_open_control_panel(void) {
    DWORD tid = g_u.thread_id.load();
    if (!g_u.running.load() || !tid) return 0;
    return PostThreadMessageA(tid, WM_UASIO_OPEN_CP, 0, 0) ? 1 : 0;
}

UASIO_API int uasio_open_control_panel_for_driver(const char* driver_name, char* err_buf, int err_len) {
    std::lock_guard<std::mutex> lk(g_u.api_mtx);
    if (g_u.running.load()) {
        DWORD tid = g_u.thread_id.load();
        if (tid && PostThreadMessageA(tid, WM_UASIO_OPEN_CP, 0, 0)) {
            copy_cstr(err_buf, err_len, "");
            return 1;
        }
    }
    stop_cp_worker_locked();
    g_u.cp_done.store(false);
    g_u.cp_ok.store(false);
    g_u.cp_error.clear();
    std::string req = driver_name ? driver_name : "";
    g_u.cp_worker = std::thread(cp_worker_main, req);
    while (!g_u.cp_done.load()) Sleep(5);
    if (!g_u.cp_ok.load()) {
        stop_cp_worker_locked();
        copy_cstr(err_buf, err_len, g_u.cp_error);
        return 0;
    }
    copy_cstr(err_buf, err_len, "");
    return 1;
}

UASIO_API int uasio_get_info(char* name_buf, int name_len,
                             double* sr_out, int* buf_size_out,
                             int* in_lat_out, int* out_lat_out,
                             int* in_ch_out, int* out_ch_out) {
    if (!g_u.running.load()) return 0;
    copy_cstr(name_buf, name_len, g_u.active_name);
    if (sr_out)       *sr_out = g_u.sample_rate;
    if (buf_size_out) *buf_size_out = static_cast<int>(g_u.buf_size);
    if (in_lat_out)   *in_lat_out = static_cast<int>(g_u.in_latency);
    if (out_lat_out)  *out_lat_out = static_cast<int>(g_u.out_latency);
    if (in_ch_out)    *in_ch_out = static_cast<int>(g_u.num_in_ch);
    if (out_ch_out)   *out_ch_out = static_cast<int>(g_u.num_out_ch);
    return 1;
}

UASIO_API void uasio_set_input_mode(int mode) {
    g_u.input_mode.store(std::max(0, std::min(3, mode)));
}

UASIO_API void uasio_get_meters(float* in_l, float* in_r, float* out_l, float* out_r) {
    if (in_l)  *in_l  = g_u.pk_in_l.load(std::memory_order_relaxed);
    if (in_r)  *in_r  = g_u.pk_in_r.load(std::memory_order_relaxed);
    if (out_l) *out_l = g_u.pk_out_l.load(std::memory_order_relaxed);
    if (out_r) *out_r = g_u.pk_out_r.load(std::memory_order_relaxed);
}

} /* extern "C" */

#endif /* _WIN32 */
