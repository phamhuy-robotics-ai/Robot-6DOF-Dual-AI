/*
 * micro_dl.hpp
 * Thu vien hoc sau (Deep Learning) tu viet bang C++17 thuan.
 * Khong su dung PyTorch, TensorFlow hay ONNX Runtime.
 *
 * Bao gom day du:
 *  - Tensor 4 chieu (N, C, H, W)
 *  - Tham so hoc duoc (Param) + thuat toan toi uu Adam
 *  - Cac lop co ban: Conv2d, BatchNorm, ConvBNAct, MaxPool2d, Upsample, Conv1d, Linear
 *  - Luu/doc trong so ra file nhi phan (.wbin)
 */
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <random>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace microdl {

using WeightMap = std::unordered_map<std::string, std::vector<float>>;

// ---------------------------------------------------------------------------
// 1. Cac ham kich hoat (Activation Functions) va dao ham cua chung
// ---------------------------------------------------------------------------

// Ham Sigmoid: ep gia tri ve khoang (0, 1)
inline float sigmoid(float x) {
    if (x >= 0.0f) {
        float e = std::exp(-x);
        return 1.0f / (1.0f + e);
    }
    float e = std::exp(x);
    return e / (1.0f + e);
}

// Ham Softplus: log(1 + e^x), luon duong (dung de tinh khoang cach canh hop)
inline float softplus(float x) {
    if (x > 20.0f) {
        return x;
    }
    if (x < -20.0f) {
        return std::exp(x);
    }
    return std::log1p(std::exp(x));
}

// Ham SiLU (Swish): f(x) = x * sigmoid(x)
inline float silu_forward(float x) {
    return x * sigmoid(x);
}

// Dao ham cua SiLU cho buoc lan truyen nguoc (Backpropagation)
inline float silu_backward(float x, float grad_out) {
    float s = sigmoid(x);
    float deriv = s * (1.0f + x * (1.0f - s));
    return grad_out * deriv;
}

// ---------------------------------------------------------------------------
// 2. Cau truc Tensor luu tru mang so thuc 4 chieu theo thu tu NCHW
//    - Voi anh 2D:      (batch, kenh, chieu_cao, chieu_rong)
//    - Voi chuoi 1D:    (batch, kenh, 1, so_buoc_thoi_gian)
//    - Voi lop Linear:  (batch, so_dac_trung, 1, 1)
// ---------------------------------------------------------------------------

struct Tensor {
    int n = 0;
    int c = 0;
    int h = 0;
    int w = 0;
    std::vector<float> data;

    Tensor() = default;

    Tensor(int batch, int channels, int height, int width)
        : n(batch),
          c(channels),
          h(height),
          w(width),
          data(static_cast<size_t>(batch) * channels * height * width, 0.0f) {}

    size_t size() const {
        return data.size();
    }

    // Truy cap phan tu tai vi tri (ni, ci, hi, wi)
    inline float& at(int ni, int ci, int hi, int wi) {
        size_t idx = (((static_cast<size_t>(ni) * c + ci) * h + hi) * w) + wi;
        return data[idx];
    }

    inline float at(int ni, int ci, int hi, int wi) const {
        size_t idx = (((static_cast<size_t>(ni) * c + ci) * h + hi) * w) + wi;
        return data[idx];
    }
};

// ---------------------------------------------------------------------------
// 3. Tham so co the hoc duoc (Weight / Bias) + Bo toi uu Adam
// ---------------------------------------------------------------------------

struct Param {
    std::string name;
    std::vector<float> data;  // Gia tri trong so hien tai
    std::vector<float> grad;  // Dao ham (gradient) tich luy sau backward
    std::vector<float> m;     // Moment bac 1 cua Adam
    std::vector<float> v;     // Moment bac 2 cua Adam

    Param() = default;

    Param(const std::string& param_name, size_t count, float init_val = 0.0f)
        : name(param_name), data(count, init_val), grad(count, 0.0f) {}

    void zero_grad() {
        if (grad.size() != data.size()) {
            grad.assign(data.size(), 0.0f);
        } else {
            std::fill(grad.begin(), grad.end(), 0.0f);
        }
    }

    // Khoi tao trong so ngau nhien theo phuong phap Kaiming He
    void init_kaiming(int fan_in, std::mt19937& rng) {
        float std_dev = std::sqrt(2.0f / std::max(1, fan_in));
        std::normal_distribution<float> dist(0.0f, std_dev);
        for (size_t i = 0; i < data.size(); ++i) {
            data[i] = dist(rng);
        }
    }

    // Cap nhat trong so 1 buoc bang thuat toan AdamW
    void adam_step(float lr, int step, float weight_decay = 1e-4f) {
        const float beta1 = 0.9f;
        const float beta2 = 0.999f;
        const float eps = 1e-8f;

        if (m.size() != data.size()) {
            m.assign(data.size(), 0.0f);
            v.assign(data.size(), 0.0f);
        }

        float corr1 = 1.0f - std::pow(beta1, static_cast<float>(step));
        float corr2 = 1.0f - std::pow(beta2, static_cast<float>(step));

        for (size_t i = 0; i < data.size(); ++i) {
            // Cat gradient o [-5, 5] de tranh no gradient khi train
            float g = std::clamp(grad[i], -5.0f, 5.0f);
            m[i] = beta1 * m[i] + (1.0f - beta1) * g;
            v[i] = beta2 * v[i] + (1.0f - beta2) * g * g;

            float m_hat = m[i] / corr1;
            float v_hat = v[i] / corr2;
            data[i] -= lr * (m_hat / (std::sqrt(v_hat) + eps) + weight_decay * data[i]);
        }
    }
};

// ---------------------------------------------------------------------------
// 4. Doc / Ghi file trong so nhi phan (.wbin)
//    Dinh dang: "WBIN" | version(4B) | flags(4B) | [len_ten | ten | so_float | du_lieu]...
// ---------------------------------------------------------------------------

struct WeightWriter {
    std::ofstream file;

    explicit WeightWriter(const std::string& path, uint32_t flags = 0)
        : file(path, std::ios::binary) {
        if (!file) {
            throw std::runtime_error("Khong mo duoc file de ghi: " + path);
        }
        const char magic[4] = {'W', 'B', 'I', 'N'};
        uint32_t version = 1;
        file.write(magic, 4);
        file.write(reinterpret_cast<const char*>(&version), 4);
        file.write(reinterpret_cast<const char*>(&flags), 4);
    }

    void write_tensor(const std::string& name, const std::vector<float>& values) {
        uint32_t name_len = static_cast<uint32_t>(name.size());
        uint32_t count = static_cast<uint32_t>(values.size());
        file.write(reinterpret_cast<const char*>(&name_len), 4);
        file.write(name.data(), name_len);
        file.write(reinterpret_cast<const char*>(&count), 4);
        file.write(reinterpret_cast<const char*>(values.data()),
                   static_cast<std::streamsize>(count * sizeof(float)));
    }
};

struct WeightReader {
    std::ifstream file;
    uint32_t version = 0;
    uint32_t flags = 0;  // flags & 1 == 1 nghia la BatchNorm da duoc gap vao Conv

    explicit WeightReader(const std::string& path)
        : file(path, std::ios::binary) {
        if (!file) {
            throw std::runtime_error("Khong mo duoc file trong so: " + path);
        }
        char magic[4] = {};
        file.read(magic, 4);
        if (std::memcmp(magic, "WBIN", 4) != 0) {
            throw std::runtime_error("File khong dung dinh dang .wbin");
        }
        file.read(reinterpret_cast<char*>(&version), 4);
        file.read(reinterpret_cast<char*>(&flags), 4);
    }

    WeightMap read_all() {
        WeightMap table;
        while (true) {
            uint32_t name_len = 0;
            if (!file.read(reinterpret_cast<char*>(&name_len), 4)) {
                break;
            }
            std::string name(name_len, '\0');
            file.read(name.data(), name_len);

            uint32_t count = 0;
            file.read(reinterpret_cast<char*>(&count), 4);
            std::vector<float> values(count);
            file.read(reinterpret_cast<char*>(values.data()),
                      static_cast<std::streamsize>(count * sizeof(float)));
            if (!file) {
                break;
            }
            table.emplace(std::move(name), std::move(values));
        }
        return table;
    }
};

inline void copy_if_exists(const WeightMap& mp, const std::string& key, std::vector<float>& dst) {
    auto it = mp.find(key);
    if (it != mp.end()) {
        dst = it->second;
    }
}

// ---------------------------------------------------------------------------
// 5. Lop tich chap 2D (Conv2d) - ho tro ca tich chap thuong va Depthwise
// ---------------------------------------------------------------------------

struct Conv2d {
    int in_ch = 0;
    int out_ch = 0;
    int kh = 3, kw = 3;
    int sh = 1, sw = 1;
    int ph = 1, pw = 1;
    int groups = 1;
    bool use_bias = false;

    Param weight;
    Param bias;
    Tensor saved_input;  // Luu lai dau vao de tinh dao ham khi train

    Conv2d() = default;

    Conv2d(const std::string& prefix, int ic, int oc, int k, int stride = 1,
           int pad = -1, int grp = 1, bool with_bias = false)
        : Conv2d(prefix, ic, oc, k, k, stride, stride,
                 pad < 0 ? k / 2 : pad, pad < 0 ? k / 2 : pad, grp, with_bias) {}

    Conv2d(const std::string& prefix, int ic, int oc,
           int kh_, int kw_, int sh_, int sw_, int ph_, int pw_,
           int grp, bool with_bias)
        : in_ch(ic), out_ch(oc),
          kh(kh_), kw(kw_), sh(sh_), sw(sw_), ph(ph_), pw(pw_),
          groups(grp), use_bias(with_bias),
          weight(prefix + ".weight", static_cast<size_t>(oc) * (ic / grp) * kh_ * kw_),
          bias(prefix + ".bias", with_bias ? static_cast<size_t>(oc) : 0, 0.0f) {}

    void init(std::mt19937& rng) {
        int fan_in = (in_ch / groups) * kh * kw;
        weight.init_kaiming(fan_in, rng);
        if (use_bias) {
            std::fill(bias.data.begin(), bias.data.end(), 0.0f);
        }
    }

    void collect_params(std::vector<Param*>& params) {
        params.push_back(&weight);
        if (use_bias) {
            params.push_back(&bias);
        }
    }

    Tensor forward(const Tensor& x, bool is_train = false) {
        if (is_train) {
            saved_input = x;
        }

        int out_h = (x.h + 2 * ph - kh) / sh + 1;
        int out_w = (x.w + 2 * pw - kw) / sw + 1;
        Tensor y(x.n, out_ch, out_h, out_w);

        const float* x_ptr = x.data.data();
        const float* w_ptr = weight.data.data();
        const float* b_ptr = use_bias ? bias.data.data() : nullptr;
        float* y_ptr = y.data.data();

        // Truong hop 1: Tich chap 1x1 (Pointwise) -> nhan thang khong can truot cua so
        if (kh == 1 && kw == 1 && sh == 1 && sw == 1 && ph == 0 && pw == 0 && groups == 1) {
            int area = out_h * out_w;
            for (int n = 0; n < x.n; ++n) {
                const float* xn = x_ptr + static_cast<size_t>(n) * in_ch * area;
                float* yn = y_ptr + static_cast<size_t>(n) * out_ch * area;
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
                for (int oc = 0; oc < out_ch; ++oc) {
                    const float* w_row = w_ptr + static_cast<size_t>(oc) * in_ch;
                    float* y_row = yn + static_cast<size_t>(oc) * area;
                    float b_val = b_ptr ? b_ptr[oc] : 0.0f;

                    for (int p = 0; p < area; ++p) {
                        y_row[p] = b_val;
                    }
                    for (int ic = 0; ic < in_ch; ++ic) {
                        float w_val = w_row[ic];
                        const float* x_row = xn + static_cast<size_t>(ic) * area;
                        for (int p = 0; p < area; ++p) {
                            y_row[p] += w_val * x_row[p];
                        }
                    }
                }
            }
            return y;
        }

        // Truong hop 2: Tich chap Depthwise (moi kenh tu loc rieng voi bo loc cua no)
        if (groups == in_ch && in_ch == out_ch) {
            for (int n = 0; n < x.n; ++n) {
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
                for (int ch = 0; ch < out_ch; ++ch) {
                    const float* xc = x_ptr + (static_cast<size_t>(n) * in_ch + ch) * x.h * x.w;
                    const float* wc = w_ptr + static_cast<size_t>(ch) * kh * kw;
                    float* yc = y_ptr + (static_cast<size_t>(n) * out_ch + ch) * out_h * out_w;
                    float b_val = b_ptr ? b_ptr[ch] : 0.0f;

                    for (int oy = 0; oy < out_h; ++oy) {
                        int y_start = oy * sh - ph;
                        for (int ox = 0; ox < out_w; ++ox) {
                            int x_start = ox * sw - pw;
                            float sum = b_val;
                            for (int r = 0; r < kh; ++r) {
                                int iy = y_start + r;
                                if (iy < 0 || iy >= x.h) continue;
                                for (int q = 0; q < kw; ++q) {
                                    int ix = x_start + q;
                                    if (ix >= 0 && ix < x.w) {
                                        sum += xc[iy * x.w + ix] * wc[r * kw + q];
                                    }
                                }
                            }
                            yc[oy * out_w + ox] = sum;
                        }
                    }
                }
            }
            return y;
        }

        // Truong hop 3: Tich chap 2D tong quat
        int ic_per_grp = in_ch / groups;
        int oc_per_grp = out_ch / groups;
        for (int n = 0; n < x.n; ++n) {
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
            for (int oc = 0; oc < out_ch; ++oc) {
                int g = oc / oc_per_grp;
                int ic_offset = g * ic_per_grp;
                const float* w_oc = w_ptr + static_cast<size_t>(oc) * ic_per_grp * kh * kw;
                float* yc = y_ptr + (static_cast<size_t>(n) * out_ch + oc) * out_h * out_w;
                float b_val = b_ptr ? b_ptr[oc] : 0.0f;

                for (int oy = 0; oy < out_h; ++oy) {
                    int y_start = oy * sh - ph;
                    for (int ox = 0; ox < out_w; ++ox) {
                        int x_start = ox * sw - pw;
                        float sum = b_val;
                        for (int ic = 0; ic < ic_per_grp; ++ic) {
                            const float* xc = x_ptr + (static_cast<size_t>(n) * in_ch + ic_offset + ic) * x.h * x.w;
                            const float* w_ic = w_oc + static_cast<size_t>(ic) * kh * kw;
                            for (int r = 0; r < kh; ++r) {
                                int iy = y_start + r;
                                if (iy < 0 || iy >= x.h) continue;
                                for (int q = 0; q < kw; ++q) {
                                    int ix = x_start + q;
                                    if (ix >= 0 && ix < x.w) {
                                        sum += xc[iy * x.w + ix] * w_ic[r * kw + q];
                                    }
                                }
                            }
                        }
                        yc[oy * out_w + ox] = sum;
                    }
                }
            }
        }
        return y;
    }

    Tensor backward(const Tensor& grad_y) {
        Tensor grad_x(saved_input.n, saved_input.c, saved_input.h, saved_input.w);
        int ic_per_grp = in_ch / groups;
        int oc_per_grp = out_ch / groups;
        int out_h = grad_y.h;
        int out_w = grad_y.w;

        for (int n = 0; n < saved_input.n; ++n) {
            for (int oc = 0; oc < out_ch; ++oc) {
                int g = oc / oc_per_grp;
                int ic_offset = g * ic_per_grp;
                const float* gy_c = grad_y.data.data() + (static_cast<size_t>(n) * out_ch + oc) * out_h * out_w;
                const float* w_oc = weight.data.data() + static_cast<size_t>(oc) * ic_per_grp * kh * kw;
                float* dw_oc = weight.grad.data() + static_cast<size_t>(oc) * ic_per_grp * kh * kw;
                float db = 0.0f;

                for (int oy = 0; oy < out_h; ++oy) {
                    int y_start = oy * sh - ph;
                    for (int ox = 0; ox < out_w; ++ox) {
                        float g_val = gy_c[oy * out_w + ox];
                        db += g_val;
                        if (g_val == 0.0f) continue;

                        int x_start = ox * sw - pw;
                        for (int ic = 0; ic < ic_per_grp; ++ic) {
                            const float* xc = saved_input.data.data() +
                                (static_cast<size_t>(n) * in_ch + ic_offset + ic) * saved_input.h * saved_input.w;
                            float* dxc = grad_x.data.data() +
                                (static_cast<size_t>(n) * in_ch + ic_offset + ic) * saved_input.h * saved_input.w;
                            const float* w_ic = w_oc + static_cast<size_t>(ic) * kh * kw;
                            float* dw_ic = dw_oc + static_cast<size_t>(ic) * kh * kw;

                            for (int r = 0; r < kh; ++r) {
                                int iy = y_start + r;
                                if (iy < 0 || iy >= saved_input.h) continue;
                                for (int q = 0; q < kw; ++q) {
                                    int ix = x_start + q;
                                    if (ix >= 0 && ix < saved_input.w) {
                                        dw_ic[r * kw + q] += g_val * xc[iy * saved_input.w + ix];
                                        dxc[iy * saved_input.w + ix] += g_val * w_ic[r * kw + q];
                                    }
                                }
                            }
                        }
                    }
                }
                if (use_bias) {
                    bias.grad[oc] += db;
                }
            }
        }
        return grad_x;
    }
};

// ---------------------------------------------------------------------------
// 6. Lop chuan hoa BatchNorm (dung chung cho ca 2D va 1D)
// ---------------------------------------------------------------------------

struct BatchNorm {
    int channels = 0;
    float eps = 1e-5f;
    float momentum = 0.1f;

    Param gamma;
    Param beta;
    std::vector<float> running_mean;
    std::vector<float> running_var;

    // Bien tam cho buoc backward
    Tensor saved_input;
    std::vector<float> batch_mean;
    std::vector<float> batch_inv_std;

    BatchNorm() = default;

    BatchNorm(const std::string& prefix, int ch)
        : channels(ch),
          gamma(prefix + ".weight", ch, 1.0f),
          beta(prefix + ".bias", ch, 0.0f),
          running_mean(ch, 0.0f),
          running_var(ch, 1.0f) {}

    void collect_params(std::vector<Param*>& params) {
        params.push_back(&gamma);
        params.push_back(&beta);
    }

    Tensor forward(const Tensor& x, bool is_train = false) {
        Tensor y(x.n, x.c, x.h, x.w);
        int area = x.h * x.w;
        int total_count = std::max(1, x.n * area);

        if (is_train) {
            saved_input = x;
            batch_mean.assign(channels, 0.0f);
            batch_inv_std.assign(channels, 1.0f);

            for (int c = 0; c < channels; ++c) {
                double sum = 0.0;
                for (int n = 0; n < x.n; ++n) {
                    const float* ptr = x.data.data() + (static_cast<size_t>(n) * channels + c) * area;
                    for (int i = 0; i < area; ++i) {
                        sum += ptr[i];
                    }
                }
                float mean = static_cast<float>(sum / total_count);

                double var_sum = 0.0;
                for (int n = 0; n < x.n; ++n) {
                    const float* ptr = x.data.data() + (static_cast<size_t>(n) * channels + c) * area;
                    for (int i = 0; i < area; ++i) {
                        double diff = ptr[i] - mean;
                        var_sum += diff * diff;
                    }
                }
                float var = static_cast<float>(var_sum / total_count);
                float inv_std = 1.0f / std::sqrt(var + eps);

                batch_mean[c] = mean;
                batch_inv_std[c] = inv_std;
                running_mean[c] = (1.0f - momentum) * running_mean[c] + momentum * mean;
                running_var[c] = (1.0f - momentum) * running_var[c] + momentum * var;

                float g = gamma.data[c];
                float b = beta.data[c];
                for (int n = 0; n < x.n; ++n) {
                    const float* xp = x.data.data() + (static_cast<size_t>(n) * channels + c) * area;
                    float* yp = y.data.data() + (static_cast<size_t>(n) * channels + c) * area;
                    for (int i = 0; i < area; ++i) {
                        yp[i] = (xp[i] - mean) * inv_std * g + b;
                    }
                }
            }
        } else {
            for (int c = 0; c < channels; ++c) {
                float inv_std = 1.0f / std::sqrt(running_var[c] + eps);
                float scale = gamma.data[c] * inv_std;
                float shift = beta.data[c] - running_mean[c] * scale;

                for (int n = 0; n < x.n; ++n) {
                    const float* xp = x.data.data() + (static_cast<size_t>(n) * channels + c) * area;
                    float* yp = y.data.data() + (static_cast<size_t>(n) * channels + c) * area;
                    for (int i = 0; i < area; ++i) {
                        yp[i] = xp[i] * scale + shift;
                    }
                }
            }
        }
        return y;
    }

    Tensor backward(const Tensor& grad_y) {
        Tensor grad_x(saved_input.n, saved_input.c, saved_input.h, saved_input.w);
        int area = saved_input.h * saved_input.w;
        float inv_m = 1.0f / static_cast<float>(std::max(1, saved_input.n * area));

        for (int c = 0; c < channels; ++c) {
            float mean = batch_mean[c];
            float inv_std = batch_inv_std[c];
            float g = gamma.data[c];

            float sum_dy = 0.0f;
            float sum_dy_xhat = 0.0f;
            for (int n = 0; n < saved_input.n; ++n) {
                const float* xp = saved_input.data.data() + (static_cast<size_t>(n) * channels + c) * area;
                const float* dyp = grad_y.data.data() + (static_cast<size_t>(n) * channels + c) * area;
                for (int i = 0; i < area; ++i) {
                    float x_hat = (xp[i] - mean) * inv_std;
                    sum_dy += dyp[i];
                    sum_dy_xhat += dyp[i] * x_hat;
                }
            }

            gamma.grad[c] += sum_dy_xhat;
            beta.grad[c] += sum_dy;

            for (int n = 0; n < saved_input.n; ++n) {
                const float* xp = saved_input.data.data() + (static_cast<size_t>(n) * channels + c) * area;
                const float* dyp = grad_y.data.data() + (static_cast<size_t>(n) * channels + c) * area;
                float* dxp = grad_x.data.data() + (static_cast<size_t>(n) * channels + c) * area;
                for (int i = 0; i < area; ++i) {
                    float x_hat = (xp[i] - mean) * inv_std;
                    dxp[i] = (g * inv_std) * (dyp[i] - inv_m * (sum_dy + x_hat * sum_dy_xhat));
                }
            }
        }
        return grad_x;
    }
};

// ---------------------------------------------------------------------------
// 7. Cum Conv2d + BatchNorm + SiLU (co ho tro gap BN vao Conv khi suy luan)
// ---------------------------------------------------------------------------

struct ConvBNAct {
    Conv2d conv;
    BatchNorm bn;
    bool use_act = true;
    bool folded = false;
    Tensor saved_bn_out;

    ConvBNAct() = default;

    ConvBNAct(const std::string& prefix, int ic, int oc, int k, int stride = 1,
              int pad = -1, int grp = 1, bool act = true)
        : conv(prefix + ".0", ic, oc, k, stride, pad, grp, false),
          bn(prefix + ".1", oc),
          use_act(act) {}

    ConvBNAct(const std::string& prefix, int ic, int oc,
              int kh, int kw, int sh, int sw, int ph, int pw,
              int grp, bool act = true)
        : conv(prefix + ".0", ic, oc, kh, kw, sh, sw, ph, pw, grp, false),
          bn(prefix + ".1", oc),
          use_act(act) {}

    void init(std::mt19937& rng) {
        conv.init(rng);
    }

    void collect_params(std::vector<Param*>& params) {
        conv.collect_params(params);
        if (!folded) {
            bn.collect_params(params);
        }
    }

    // Gap truc tiep BatchNorm vao Weight va Bias cua Conv de giam phep tinh tren Pi 5
    void fold_bn_into_conv() {
        if (folded) {
            return;
        }
        conv.use_bias = true;
        conv.bias.data.assign(conv.out_ch, 0.0f);
        size_t fan = conv.weight.data.size() / static_cast<size_t>(conv.out_ch);

        for (int oc = 0; oc < conv.out_ch; ++oc) {
            float scale = bn.gamma.data[oc] / std::sqrt(bn.running_var[oc] + bn.eps);
            conv.bias.data[oc] = bn.beta.data[oc] - bn.running_mean[oc] * scale;

            float* w_row = conv.weight.data.data() + static_cast<size_t>(oc) * fan;
            for (size_t i = 0; i < fan; ++i) {
                w_row[i] *= scale;
            }
        }
        folded = true;
    }

    void save(WeightWriter& writer, bool save_folded) const {
        writer.write_tensor(conv.weight.name, conv.weight.data);
        if (save_folded) {
            writer.write_tensor(conv.bias.name, conv.bias.data);
        } else {
            writer.write_tensor(bn.gamma.name, bn.gamma.data);
            writer.write_tensor(bn.beta.name, bn.beta.data);
            writer.write_tensor(bn.gamma.name + ".rm", bn.running_mean);
            writer.write_tensor(bn.gamma.name + ".rv", bn.running_var);
        }
    }

    void load(const WeightMap& mp, bool is_folded) {
        copy_if_exists(mp, conv.weight.name, conv.weight.data);
        if (is_folded) {
            folded = true;
            conv.use_bias = true;
            conv.bias.data.assign(conv.out_ch, 0.0f);
            copy_if_exists(mp, conv.bias.name, conv.bias.data);
        } else {
            folded = false;
            copy_if_exists(mp, bn.gamma.name, bn.gamma.data);
            copy_if_exists(mp, bn.beta.name, bn.beta.data);
            copy_if_exists(mp, bn.gamma.name + ".rm", bn.running_mean);
            copy_if_exists(mp, bn.gamma.name + ".rv", bn.running_var);
        }
    }

    Tensor forward(const Tensor& x, bool is_train = false) {
        Tensor h = conv.forward(x, is_train);
        if (!folded) {
            h = bn.forward(h, is_train);
        }
        if (is_train && use_act) {
            saved_bn_out = h;
        }
        if (use_act) {
            for (size_t i = 0; i < h.size(); ++i) {
                h.data[i] = silu_forward(h.data[i]);
            }
        }
        return h;
    }

    Tensor backward(const Tensor& grad_y) {
        Tensor grad_h = grad_y;
        if (use_act) {
            for (size_t i = 0; i < grad_h.size(); ++i) {
                grad_h.data[i] = silu_backward(saved_bn_out.data[i], grad_h.data[i]);
            }
        }
        if (!folded) {
            grad_h = bn.backward(grad_h);
        }
        return conv.backward(grad_h);
    }
};

// ---------------------------------------------------------------------------
// 8. MaxPool2d va Phong to anh gan nhat (Upsample Nearest) cho nhanh FPN
// ---------------------------------------------------------------------------

struct MaxPool2d {
    int k = 5;
    int stride = 1;
    int pad = 2;
    std::vector<int> argmax;
    int in_n = 0, in_c = 0, in_h = 0, in_w = 0;

    MaxPool2d(int k_ = 5, int s_ = 1, int p_ = 2) : k(k_), stride(s_), pad(p_) {}

    Tensor forward(const Tensor& x, bool is_train = false) {
        int out_h = (x.h + 2 * pad - k) / stride + 1;
        int out_w = (x.w + 2 * pad - k) / stride + 1;
        Tensor y(x.n, x.c, out_h, out_w);

        if (is_train) {
            in_n = x.n;
            in_c = x.c;
            in_h = x.h;
            in_w = x.w;
            argmax.assign(y.size(), -1);
        }

        for (int n = 0; n < x.n; ++n) {
            for (int c = 0; c < x.c; ++c) {
                const float* xc = x.data.data() + (static_cast<size_t>(n) * x.c + c) * x.h * x.w;
                float* yc = y.data.data() + (static_cast<size_t>(n) * x.c + c) * out_h * out_w;
                int* am = is_train ? (argmax.data() + (static_cast<size_t>(n) * x.c + c) * out_h * out_w) : nullptr;

                for (int oy = 0; oy < out_h; ++oy) {
                    int y0 = oy * stride - pad;
                    for (int ox = 0; ox < out_w; ++ox) {
                        int x0 = ox * stride - pad;
                        float best = -1e30f;
                        int best_idx = 0;

                        for (int r = 0; r < k; ++r) {
                            int iy = y0 + r;
                            if (iy < 0 || iy >= x.h) continue;
                            for (int q = 0; q < k; ++q) {
                                int ix = x0 + q;
                                if (ix < 0 || ix >= x.w) continue;
                                int pos = iy * x.w + ix;
                                if (xc[pos] > best) {
                                    best = xc[pos];
                                    best_idx = pos;
                                }
                            }
                        }
                        yc[oy * out_w + ox] = best;
                        if (am) {
                            am[oy * out_w + ox] = best_idx;
                        }
                    }
                }
            }
        }
        return y;
    }

    Tensor backward(const Tensor& grad_y) const {
        Tensor grad_x(in_n, in_c, in_h, in_w);
        int out_area = grad_y.h * grad_y.w;
        int in_area = in_h * in_w;

        for (int n = 0; n < in_n; ++n) {
            for (int c = 0; c < in_c; ++c) {
                const float* gy = grad_y.data.data() + (static_cast<size_t>(n) * in_c + c) * out_area;
                const int* am = argmax.data() + (static_cast<size_t>(n) * in_c + c) * out_area;
                float* gx = grad_x.data.data() + (static_cast<size_t>(n) * in_c + c) * in_area;
                for (int i = 0; i < out_area; ++i) {
                    if (am[i] >= 0) {
                        gx[am[i]] += gy[i];
                    }
                }
            }
        }
        return grad_x;
    }
};

inline Tensor upsample_nearest(const Tensor& x, int target_h, int target_w) {
    Tensor y(x.n, x.c, target_h, target_w);
    for (int n = 0; n < x.n; ++n) {
        for (int c = 0; c < x.c; ++c) {
            const float* xc = x.data.data() + (static_cast<size_t>(n) * x.c + c) * x.h * x.w;
            float* yc = y.data.data() + (static_cast<size_t>(n) * x.c + c) * target_h * target_w;
            for (int oy = 0; oy < target_h; ++oy) {
                int iy = std::min(x.h - 1, (oy * x.h) / target_h);
                for (int ox = 0; ox < target_w; ++ox) {
                    int ix = std::min(x.w - 1, (ox * x.w) / target_w);
                    yc[oy * target_w + ox] = xc[iy * x.w + ix];
                }
            }
        }
    }
    return y;
}

inline Tensor upsample_nearest_backward(const Tensor& grad_y, int src_h, int src_w) {
    Tensor grad_x(grad_y.n, grad_y.c, src_h, src_w);
    for (int n = 0; n < grad_y.n; ++n) {
        for (int c = 0; c < grad_y.c; ++c) {
            const float* gy = grad_y.data.data() + (static_cast<size_t>(n) * grad_y.c + c) * grad_y.h * grad_y.w;
            float* gx = grad_x.data.data() + (static_cast<size_t>(n) * grad_y.c + c) * src_h * src_w;
            for (int oy = 0; oy < grad_y.h; ++oy) {
                int iy = std::min(src_h - 1, (oy * src_h) / grad_y.h);
                for (int ox = 0; ox < grad_y.w; ++ox) {
                    int ix = std::min(src_w - 1, (ox * src_w) / grad_y.w);
                    gx[iy * src_w + ix] += gy[oy * grad_y.w + ox];
                }
            }
        }
    }
    return grad_x;
}

// ---------------------------------------------------------------------------
// 9. Lop tich chap 1D co gian cach (Dilated Conv1d) cho mang giong noi
// ---------------------------------------------------------------------------

struct Conv1d {
    int in_ch = 0;
    int out_ch = 0;
    int k = 1;
    int stride = 1;
    int pad = 0;
    int dilation = 1;
    int groups = 1;
    bool use_bias = false;

    Param weight;
    Param bias;
    Tensor saved_input;

    Conv1d() = default;

    Conv1d(const std::string& prefix, int ic, int oc, int k_,
           int s_ = 1, int p_ = 0, int d_ = 1, int grp = 1, bool with_bias = false)
        : in_ch(ic), out_ch(oc), k(k_), stride(s_), pad(p_),
          dilation(d_), groups(grp), use_bias(with_bias),
          weight(prefix + ".weight", static_cast<size_t>(oc) * (ic / grp) * k_),
          bias(prefix + ".bias", with_bias ? static_cast<size_t>(oc) : 0, 0.0f) {}

    void init(std::mt19937& rng) {
        weight.init_kaiming((in_ch / groups) * k, rng);
        if (use_bias) {
            std::fill(bias.data.begin(), bias.data.end(), 0.0f);
        }
    }

    void collect_params(std::vector<Param*>& params) {
        params.push_back(&weight);
        if (use_bias) {
            params.push_back(&bias);
        }
    }

    Tensor forward(const Tensor& x, bool is_train = false) {
        if (is_train) {
            saved_input = x;
        }
        int T = x.w;
        int out_T = (T + 2 * pad - dilation * (k - 1) - 1) / stride + 1;
        Tensor y(x.n, out_ch, 1, out_T);

        int ic_per_grp = in_ch / groups;
        int oc_per_grp = out_ch / groups;

        for (int n = 0; n < x.n; ++n) {
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
            for (int oc = 0; oc < out_ch; ++oc) {
                int g = oc / oc_per_grp;
                int ic_offset = g * ic_per_grp;
                const float* w_oc = weight.data.data() + static_cast<size_t>(oc) * ic_per_grp * k;
                float* yc = y.data.data() + (static_cast<size_t>(n) * out_ch + oc) * out_T;
                float b_val = use_bias ? bias.data[oc] : 0.0f;

                for (int t = 0; t < out_T; ++t) {
                    int t_start = t * stride - pad;
                    float sum = b_val;
                    for (int ic = 0; ic < ic_per_grp; ++ic) {
                        const float* xc = x.data.data() + (static_cast<size_t>(n) * in_ch + ic_offset + ic) * T;
                        const float* w_ic = w_oc + static_cast<size_t>(ic) * k;
                        for (int q = 0; q < k; ++q) {
                            int it = t_start + q * dilation;
                            if (it >= 0 && it < T) {
                                sum += xc[it] * w_ic[q];
                            }
                        }
                    }
                    yc[t] = sum;
                }
            }
        }
        return y;
    }

    Tensor backward(const Tensor& grad_y) {
        int T = saved_input.w;
        int out_T = grad_y.w;
        Tensor grad_x(saved_input.n, in_ch, 1, T);

        int ic_per_grp = in_ch / groups;
        int oc_per_grp = out_ch / groups;

        for (int n = 0; n < saved_input.n; ++n) {
            for (int oc = 0; oc < out_ch; ++oc) {
                int g = oc / oc_per_grp;
                int ic_offset = g * ic_per_grp;
                const float* gy_c = grad_y.data.data() + (static_cast<size_t>(n) * out_ch + oc) * out_T;
                const float* w_oc = weight.data.data() + static_cast<size_t>(oc) * ic_per_grp * k;
                float* dw_oc = weight.grad.data() + static_cast<size_t>(oc) * ic_per_grp * k;
                float db = 0.0f;

                for (int t = 0; t < out_T; ++t) {
                    float g_val = gy_c[t];
                    db += g_val;
                    if (g_val == 0.0f) continue;

                    int t_start = t * stride - pad;
                    for (int ic = 0; ic < ic_per_grp; ++ic) {
                        const float* xc = saved_input.data.data() + (static_cast<size_t>(n) * in_ch + ic_offset + ic) * T;
                        float* dxc = grad_x.data.data() + (static_cast<size_t>(n) * in_ch + ic_offset + ic) * T;
                        const float* w_ic = w_oc + static_cast<size_t>(ic) * k;
                        float* dw_ic = dw_oc + static_cast<size_t>(ic) * k;
                        for (int q = 0; q < k; ++q) {
                            int it = t_start + q * dilation;
                            if (it >= 0 && it < T) {
                                dw_ic[q] += g_val * xc[it];
                                dxc[it] += g_val * w_ic[q];
                            }
                        }
                    }
                }
                if (use_bias) {
                    bias.grad[oc] += db;
                }
            }
        }
        return grad_x;
    }
};

// ---------------------------------------------------------------------------
// 10. Lop ket noi day du (Fully Connected / Linear)
// ---------------------------------------------------------------------------

struct Linear {
    int in_features = 0;
    int out_features = 0;
    bool use_bias = true;

    Param weight;
    Param bias;
    Tensor saved_input;

    Linear() = default;

    Linear(const std::string& prefix, int in_f, int out_f, bool with_bias = true)
        : in_features(in_f), out_features(out_f), use_bias(with_bias),
          weight(prefix + ".weight", static_cast<size_t>(out_f) * in_f),
          bias(prefix + ".bias", with_bias ? static_cast<size_t>(out_f) : 0, 0.0f) {}

    void init(std::mt19937& rng) {
        weight.init_kaiming(in_features, rng);
        if (use_bias) {
            std::fill(bias.data.begin(), bias.data.end(), 0.0f);
        }
    }

    void collect_params(std::vector<Param*>& params) {
        params.push_back(&weight);
        if (use_bias) {
            params.push_back(&bias);
        }
    }

    Tensor forward(const Tensor& x, bool is_train = false) {
        if (is_train) {
            saved_input = x;
        }
        Tensor y(x.n, out_features, 1, 1);

        for (int n = 0; n < x.n; ++n) {
            const float* xn = x.data.data() + static_cast<size_t>(n) * in_features;
            float* yn = y.data.data() + static_cast<size_t>(n) * out_features;
            for (int o = 0; o < out_features; ++o) {
                const float* w_row = weight.data.data() + static_cast<size_t>(o) * in_features;
                float sum = use_bias ? bias.data[o] : 0.0f;
                for (int i = 0; i < in_features; ++i) {
                    sum += xn[i] * w_row[i];
                }
                yn[o] = sum;
            }
        }
        return y;
    }

    Tensor backward(const Tensor& grad_y) {
        Tensor grad_x(saved_input.n, in_features, 1, 1);

        for (int n = 0; n < saved_input.n; ++n) {
            const float* xn = saved_input.data.data() + static_cast<size_t>(n) * in_features;
            const float* gyn = grad_y.data.data() + static_cast<size_t>(n) * out_features;
            float* gxn = grad_x.data.data() + static_cast<size_t>(n) * in_features;

            for (int o = 0; o < out_features; ++o) {
                float g_val = gyn[o];
                if (use_bias) {
                    bias.grad[o] += g_val;
                }
                const float* w_row = weight.data.data() + static_cast<size_t>(o) * in_features;
                float* dw_row = weight.grad.data() + static_cast<size_t>(o) * in_features;
                for (int i = 0; i < in_features; ++i) {
                    dw_row[i] += g_val * xn[i];
                    gxn[i] += g_val * w_row[i];
                }
            }
        }
        return grad_x;
    }
};

// ---------------------------------------------------------------------------
// 11. Cac phep toan tien ich tren Tensor va Ham mat mat Cross-Entropy
// ---------------------------------------------------------------------------

inline Tensor add_tensors(const Tensor& a, const Tensor& b) {
    Tensor out(a.n, a.c, a.h, a.w);
    for (size_t i = 0; i < a.size(); ++i) {
        out.data[i] = a.data[i] + b.data[i];
    }
    return out;
}

inline Tensor concat_channels(const std::vector<Tensor>& list) {
    int total_c = 0;
    for (const auto& t : list) {
        total_c += t.c;
    }
    const Tensor& ref = list[0];
    Tensor out(ref.n, total_c, ref.h, ref.w);
    int area = ref.h * ref.w;

    for (int n = 0; n < ref.n; ++n) {
        int c_offset = 0;
        for (const auto& t : list) {
            size_t count = static_cast<size_t>(t.c) * area;
            std::memcpy(
                out.data.data() + (static_cast<size_t>(n) * total_c + c_offset) * area,
                t.data.data() + static_cast<size_t>(n) * count,
                count * sizeof(float)
            );
            c_offset += t.c;
        }
    }
    return out;
}

inline std::vector<Tensor> split_channels(const Tensor& x, const std::vector<int>& parts_c) {
    std::vector<Tensor> result;
    int area = x.h * x.w;
    int c_offset = 0;

    for (int ch : parts_c) {
        Tensor sub(x.n, ch, x.h, x.w);
        size_t count = static_cast<size_t>(ch) * area;
        for (int n = 0; n < x.n; ++n) {
            std::memcpy(
                sub.data.data() + static_cast<size_t>(n) * count,
                x.data.data() + (static_cast<size_t>(n) * x.c + c_offset) * area,
                count * sizeof(float)
            );
        }
        result.push_back(std::move(sub));
        c_offset += ch;
    }
    return result;
}

// Tinh Softmax + Cross-Entropy Loss va tra ve luon dao ham theo logits
inline float cross_entropy_loss(const Tensor& logits, const std::vector<int>& targets,
                                Tensor& grad_logits, float loss_weight = 1.0f) {
    grad_logits = Tensor(logits.n, logits.c, 1, 1);
    float total_loss = 0.0f;
    float scale = loss_weight / static_cast<float>(std::max(1, logits.n));

    for (int n = 0; n < logits.n; ++n) {
        const float* row = logits.data.data() + static_cast<size_t>(n) * logits.c;
        float* grad_row = grad_logits.data.data() + static_cast<size_t>(n) * logits.c;

        // Tru gia tri lon nhat de ham exp khong bi tran so
        float max_val = row[0];
        for (int c = 1; c < logits.c; ++c) {
            max_val = std::max(max_val, row[c]);
        }

        float sum_exp = 0.0f;
        for (int c = 0; c < logits.c; ++c) {
            grad_row[c] = std::exp(row[c] - max_val);
            sum_exp += grad_row[c];
        }

        int label = std::clamp(targets[n], 0, logits.c - 1);
        float prob_true = std::max(1e-7f, grad_row[label] / sum_exp);
        total_loss -= std::log(prob_true);

        // Dao ham dep cua Softmax + CrossEntropy: (p - y_one_hot)
        for (int c = 0; c < logits.c; ++c) {
            float prob = grad_row[c] / sum_exp;
            float y_true = (c == label) ? 1.0f : 0.0f;
            grad_row[c] = (prob - y_true) * scale;
        }
    }

    return (total_loss / static_cast<float>(std::max(1, logits.n))) * loss_weight;
}

}  // namespace microdl
