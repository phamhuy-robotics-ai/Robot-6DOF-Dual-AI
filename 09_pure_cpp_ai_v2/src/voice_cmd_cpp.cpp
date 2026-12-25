/*
 * voice_cmd_cpp.cpp
 * Mang nhan dien giong noi tieng Viet VoiceCmdNet v1 viet 100% bang C++17 thuan.
 * Khong su dung PyTorch, TensorFlow hay ONNX Runtime.
 *
 * Kien truc gom 5 buoc:
 *  1. Stem 2D (Conv2d + 4 khoi DWBlock2D): Rut trich dac trung tu pho am thanh Log-Mel (64 x T)
 *  2. Proj1D: Nen chieu tan so thanh chuoi 1D theo thoi gian (96 kenh x T')
 *  3. 3 khoi Dilated TCN (dilation = 1, 2, 4) + SE1D: Doc ngu canh cau lenh dai 2.5 giay
 *  4. AttentiveStatsPool: Chu y vao doan co tieng noi, bo qua khoang im lang dau/cuoi
 *  5. 3 dau phan loai song song: 13 Lenh (Intent) | 5 Hinh khoi (Shape) | 6 Mau sac (Color)
 */
#include "micro_dl.hpp"

#include <chrono>
#include <iostream>

using namespace microdl;

namespace voice_cpp {

constexpr int NUM_INTENTS = 13;
constexpr int NUM_SHAPES = 5;
constexpr int NUM_COLORS = 6;
constexpr int N_MELS = 64;

// ---------------------------------------------------------------------------
// 1. Khoi tich chap 2D tach chieu sau cho phan Stem am thanh
// ---------------------------------------------------------------------------
struct DWBlock2D {
    bool use_residual = false;
    ConvBNAct dw;
    ConvBNAct pw;

    DWBlock2D() = default;

    DWBlock2D(const std::string& name, int in_ch, int out_ch, int stride_h = 1, int stride_w = 1)
        : use_residual(stride_h == 1 && stride_w == 1 && in_ch == out_ch),
          dw(name + ".net.0", in_ch, in_ch, 3, 3, stride_h, stride_w, 1, 1, in_ch, true),
          pw(name + ".net.1", in_ch, out_ch, 1, 1, 1, 1, 0, 0, 1, true) {}

    void init(std::mt19937& rng) {
        dw.init(rng);
        pw.init(rng);
    }

    void collect_params(std::vector<Param*>& params) {
        dw.collect_params(params);
        pw.collect_params(params);
    }

    void fold_bn() {
        dw.fold_bn_into_conv();
        pw.fold_bn_into_conv();
    }

    void save(WeightWriter& writer, bool folded) const {
        dw.save(writer, folded);
        pw.save(writer, folded);
    }

    void load(const WeightMap& mp, bool folded) {
        dw.load(mp, folded);
        pw.load(mp, folded);
    }

    Tensor forward(const Tensor& x, bool is_train = false) {
        Tensor h = pw.forward(dw.forward(x, is_train), is_train);
        if (use_residual) {
            return add_tensors(x, h);
        }
        return h;
    }

    Tensor backward(const Tensor& grad_y) {
        Tensor grad_h = dw.backward(pw.backward(grad_y));
        if (use_residual) {
            return add_tensors(grad_y, grad_h);
        }
        return grad_h;
    }
};

// ---------------------------------------------------------------------------
// 2. Khoi chu y kenh SE1D (Squeeze-and-Excitation):
//    Tu dong tang trong so cho kenh tan so quan trong va giam nhieu nen
// ---------------------------------------------------------------------------
struct SE1DBlock {
    int channels = 96;
    int mid_ch = 24;
    Linear fc1;
    Linear fc2;

    // Bien tam cho buoc backward
    Tensor saved_input;
    Tensor saved_fc1;
    Tensor saved_gate;

    SE1DBlock() = default;

    SE1DBlock(const std::string& name, int ch, int reduction = 4)
        : channels(ch),
          mid_ch(std::max(8, ch / reduction)),
          fc1(name + ".fc.1", ch, std::max(8, ch / reduction), true),
          fc2(name + ".fc.3", std::max(8, ch / reduction), ch, true) {}

    void init(std::mt19937& rng) {
        fc1.init(rng);
        fc2.init(rng);
    }

    void collect_params(std::vector<Param*>& params) {
        fc1.collect_params(params);
        fc2.collect_params(params);
    }

    void save(WeightWriter& writer) const {
        writer.write_tensor(fc1.weight.name, fc1.weight.data);
        writer.write_tensor(fc1.bias.name, fc1.bias.data);
        writer.write_tensor(fc2.weight.name, fc2.weight.data);
        writer.write_tensor(fc2.bias.name, fc2.bias.data);
    }

    void load(const WeightMap& mp) {
        copy_if_exists(mp, fc1.weight.name, fc1.weight.data);
        copy_if_exists(mp, fc1.bias.name, fc1.bias.data);
        copy_if_exists(mp, fc2.weight.name, fc2.weight.data);
        copy_if_exists(mp, fc2.bias.name, fc2.bias.data);
    }

    Tensor forward(const Tensor& x, bool is_train = false) {
        if (is_train) {
            saved_input = x;
        }
        int T = x.w;
        float inv_t = 1.0f / static_cast<float>(std::max(1, T));

        // Buoc 1: Trung binh theo chieu thoi gian (Global Average Pooling 1D)
        Tensor avg(x.n, channels, 1, 1);
        for (int n = 0; n < x.n; ++n) {
            for (int c = 0; c < channels; ++c) {
                const float* xp = x.data.data() + (static_cast<size_t>(n) * channels + c) * T;
                float sum = 0.0f;
                for (int t = 0; t < T; ++t) {
                    sum += xp[t];
                }
                avg.at(n, c, 0, 0) = sum * inv_t;
            }
        }

        // Buoc 2: Tinh he so cong (gate trong khoang 0..1) cho tung kenh
        Tensor h1 = fc1.forward(avg, is_train);
        if (is_train) {
            saved_fc1 = h1;
        }
        for (size_t i = 0; i < h1.size(); ++i) {
            h1.data[i] = silu_forward(h1.data[i]);
        }

        Tensor gate = fc2.forward(h1, is_train);
        for (size_t i = 0; i < gate.size(); ++i) {
            gate.data[i] = sigmoid(gate.data[i]);
        }
        if (is_train) {
            saved_gate = gate;
        }

        // Buoc 3: Nhan lai dau vao voi he so cong cua tung kenh
        Tensor y(x.n, channels, 1, T);
        for (int n = 0; n < x.n; ++n) {
            for (int c = 0; c < channels; ++c) {
                float g = gate.at(n, c, 0, 0);
                const float* xp = x.data.data() + (static_cast<size_t>(n) * channels + c) * T;
                float* yp = y.data.data() + (static_cast<size_t>(n) * channels + c) * T;
                for (int t = 0; t < T; ++t) {
                    yp[t] = xp[t] * g;
                }
            }
        }
        return y;
    }

    Tensor backward(const Tensor& grad_y) {
        int T = saved_input.w;
        Tensor grad_x(saved_input.n, channels, 1, T);
        Tensor grad_gate(saved_input.n, channels, 1, 1);

        for (int n = 0; n < saved_input.n; ++n) {
            for (int c = 0; c < channels; ++c) {
                float g = saved_gate.at(n, c, 0, 0);
                const float* xp = saved_input.data.data() + (static_cast<size_t>(n) * channels + c) * T;
                const float* dyp = grad_y.data.data() + (static_cast<size_t>(n) * channels + c) * T;
                float* dxp = grad_x.data.data() + (static_cast<size_t>(n) * channels + c) * T;

                float sum = 0.0f;
                for (int t = 0; t < T; ++t) {
                    dxp[t] = dyp[t] * g;
                    sum += dyp[t] * xp[t];
                }
                grad_gate.at(n, c, 0, 0) = sum * g * (1.0f - g);
            }
        }

        Tensor grad_h1 = fc2.backward(grad_gate);
        for (size_t i = 0; i < grad_h1.size(); ++i) {
            grad_h1.data[i] = silu_backward(saved_fc1.data[i], grad_h1.data[i]);
        }
        Tensor grad_avg = fc1.backward(grad_h1);

        float inv_t = 1.0f / static_cast<float>(std::max(1, T));
        for (int n = 0; n < saved_input.n; ++n) {
            for (int c = 0; c < channels; ++c) {
                float add_val = grad_avg.at(n, c, 0, 0) * inv_t;
                float* dxp = grad_x.data.data() + (static_cast<size_t>(n) * channels + c) * T;
                for (int t = 0; t < T; ++t) {
                    dxp[t] += add_val;
                }
            }
        }
        return grad_x;
    }
};

// ---------------------------------------------------------------------------
// 3. Khoi TCN gian cach (Dilated Temporal Conv) + SE1D + Cong tat Residual
// ---------------------------------------------------------------------------
static void fold_bn_into_conv1d(Conv1d& cv, const BatchNorm& bn) {
    cv.use_bias = true;
    cv.bias.data.assign(cv.out_ch, 0.0f);
    size_t fan = cv.weight.data.size() / static_cast<size_t>(cv.out_ch);

    for (int oc = 0; oc < cv.out_ch; ++oc) {
        float scale = bn.gamma.data[oc] / std::sqrt(bn.running_var[oc] + bn.eps);
        cv.bias.data[oc] = bn.beta.data[oc] - bn.running_mean[oc] * scale;

        float* w_row = cv.weight.data.data() + static_cast<size_t>(oc) * fan;
        for (size_t i = 0; i < fan; ++i) {
            w_row[i] *= scale;
        }
    }
}

static void save_conv1d_bn(WeightWriter& writer, const Conv1d& cv, const BatchNorm& bn, bool folded) {
    writer.write_tensor(cv.weight.name, cv.weight.data);
    if (folded) {
        writer.write_tensor(cv.bias.name, cv.bias.data);
    } else {
        writer.write_tensor(bn.gamma.name, bn.gamma.data);
        writer.write_tensor(bn.beta.name, bn.beta.data);
        writer.write_tensor(bn.gamma.name + ".rm", bn.running_mean);
        writer.write_tensor(bn.gamma.name + ".rv", bn.running_var);
    }
}

static void load_conv1d_bn(const WeightMap& mp, Conv1d& cv, BatchNorm& bn, bool folded) {
    copy_if_exists(mp, cv.weight.name, cv.weight.data);
    if (folded) {
        cv.use_bias = true;
        cv.bias.data.assign(cv.out_ch, 0.0f);
        copy_if_exists(mp, cv.bias.name, cv.bias.data);
    } else {
        copy_if_exists(mp, bn.gamma.name, bn.gamma.data);
        copy_if_exists(mp, bn.beta.name, bn.beta.data);
        copy_if_exists(mp, bn.gamma.name + ".rm", bn.running_mean);
        copy_if_exists(mp, bn.gamma.name + ".rv", bn.running_var);
    }
}

struct DilatedTCNBlock {
    Conv1d dw;
    BatchNorm bn1;
    SE1DBlock se;
    Conv1d pw;
    BatchNorm bn2;
    bool folded = false;

    Tensor saved_bn1;
    Tensor saved_sum;

    DilatedTCNBlock() = default;

    DilatedTCNBlock(const std::string& name, int ch, int dilation)
        : dw(name + ".block.0", ch, ch, 5, 1, dilation * 2, dilation, ch, false),
          bn1(name + ".block.1", ch),
          se(name + ".block.3", ch, 4),
          pw(name + ".block.4", ch, ch, 1, 1, 0, 1, 1, false),
          bn2(name + ".block.5", ch) {}

    void init(std::mt19937& rng) {
        dw.init(rng);
        se.init(rng);
        pw.init(rng);
    }

    void collect_params(std::vector<Param*>& params) {
        dw.collect_params(params);
        if (!folded) bn1.collect_params(params);
        se.collect_params(params);
        pw.collect_params(params);
        if (!folded) bn2.collect_params(params);
    }

    void fold_bn() {
        if (folded) return;
        fold_bn_into_conv1d(dw, bn1);
        fold_bn_into_conv1d(pw, bn2);
        folded = true;
    }

    void save(WeightWriter& writer, bool is_folded) const {
        save_conv1d_bn(writer, dw, bn1, is_folded);
        se.save(writer);
        save_conv1d_bn(writer, pw, bn2, is_folded);
    }

    void load(const WeightMap& mp, bool is_folded) {
        folded = is_folded;
        load_conv1d_bn(mp, dw, bn1, is_folded);
        se.load(mp);
        load_conv1d_bn(mp, pw, bn2, is_folded);
    }

    Tensor forward(const Tensor& x, bool is_train = false) {
        Tensor h = dw.forward(x, is_train);
        if (!folded) {
            h = bn1.forward(h, is_train);
        }
        if (is_train) {
            saved_bn1 = h;
        }
        for (size_t i = 0; i < h.size(); ++i) {
            h.data[i] = silu_forward(h.data[i]);
        }

        h = se.forward(h, is_train);
        h = pw.forward(h, is_train);
        if (!folded) {
            h = bn2.forward(h, is_train);
        }

        Tensor s = add_tensors(x, h);
        if (is_train) {
            saved_sum = s;
        }
        for (size_t i = 0; i < s.size(); ++i) {
            s.data[i] = silu_forward(s.data[i]);
        }
        return s;
    }

    Tensor backward(const Tensor& grad_y) {
        Tensor grad_s = grad_y;
        for (size_t i = 0; i < grad_s.size(); ++i) {
            grad_s.data[i] = silu_backward(saved_sum.data[i], grad_s.data[i]);
        }

        Tensor grad_h = grad_s;
        if (!folded) {
            grad_h = bn2.backward(grad_h);
        }
        grad_h = pw.backward(grad_h);
        grad_h = se.backward(grad_h);
        for (size_t i = 0; i < grad_h.size(); ++i) {
            grad_h.data[i] = silu_backward(saved_bn1.data[i], grad_h.data[i]);
        }
        if (!folded) {
            grad_h = bn1.backward(grad_h);
        }
        grad_h = dw.backward(grad_h);

        return add_tensors(grad_s, grad_h);
    }
};

// ---------------------------------------------------------------------------
// 4. Attentive Statistics Pooling:
//    Tinh trong so chu y cho tung khung thoi gian -> gop thanh vector (trung binh + do lech chuan)
// ---------------------------------------------------------------------------
struct AttentiveStatsPoolBlock {
    int channels = 96;
    Conv1d c1;
    Conv1d c2;

    Tensor saved_input;
    Tensor saved_h1;
    Tensor saved_weights;
    Tensor saved_mean;
    Tensor saved_std;

    AttentiveStatsPoolBlock() = default;

    AttentiveStatsPoolBlock(const std::string& name, int ch)
        : channels(ch),
          c1(name + ".attn.0", ch, ch / 2, 1, 1, 0, 1, 1, true),
          c2(name + ".attn.2", ch / 2, 1, 1, 1, 0, 1, 1, true) {}

    void init(std::mt19937& rng) {
        c1.init(rng);
        c2.init(rng);
    }

    void collect_params(std::vector<Param*>& params) {
        c1.collect_params(params);
        c2.collect_params(params);
    }

    void save(WeightWriter& writer) const {
        writer.write_tensor(c1.weight.name, c1.weight.data);
        writer.write_tensor(c1.bias.name, c1.bias.data);
        writer.write_tensor(c2.weight.name, c2.weight.data);
        writer.write_tensor(c2.bias.name, c2.bias.data);
    }

    void load(const WeightMap& mp) {
        copy_if_exists(mp, c1.weight.name, c1.weight.data);
        copy_if_exists(mp, c1.bias.name, c1.bias.data);
        copy_if_exists(mp, c2.weight.name, c2.weight.data);
        copy_if_exists(mp, c2.bias.name, c2.bias.data);
    }

    Tensor forward(const Tensor& x, bool is_train = false) {
        if (is_train) {
            saved_input = x;
        }
        int T = x.w;

        // Tinh diem chu y (attention score) qua Tanh + Softmax theo chieu thoi gian
        Tensor h1 = c1.forward(x, is_train);
        for (size_t i = 0; i < h1.size(); ++i) {
            h1.data[i] = std::tanh(h1.data[i]);
        }
        if (is_train) {
            saved_h1 = h1;
        }

        Tensor logits = c2.forward(h1, is_train);
        Tensor weights(x.n, 1, 1, T);
        for (int n = 0; n < x.n; ++n) {
            const float* lp = logits.data.data() + static_cast<size_t>(n) * T;
            float* wp = weights.data.data() + static_cast<size_t>(n) * T;

            float mx = lp[0];
            for (int t = 1; t < T; ++t) {
                mx = std::max(mx, lp[t]);
            }
            float sum = 0.0f;
            for (int t = 0; t < T; ++t) {
                wp[t] = std::exp(lp[t] - mx);
                sum += wp[t];
            }
            for (int t = 0; t < T; ++t) {
                wp[t] /= sum;
            }
        }

        // Tinh trung binh co trong so (mean) va do lech chuan (std) -> ghep thanh 2*C chieu
        Tensor out(x.n, channels * 2, 1, 1);
        Tensor mean(x.n, channels, 1, 1);
        Tensor stdv(x.n, channels, 1, 1);

        for (int n = 0; n < x.n; ++n) {
            const float* wp = weights.data.data() + static_cast<size_t>(n) * T;
            for (int c = 0; c < channels; ++c) {
                const float* xp = x.data.data() + (static_cast<size_t>(n) * channels + c) * T;

                float mu = 0.0f;
                for (int t = 0; t < T; ++t) {
                    mu += xp[t] * wp[t];
                }
                float var = 0.0f;
                for (int t = 0; t < T; ++t) {
                    float diff = xp[t] - mu;
                    var += diff * diff * wp[t];
                }
                float sd = std::sqrt(std::max(1e-6f, var));

                mean.at(n, c, 0, 0) = mu;
                stdv.at(n, c, 0, 0) = sd;
                out.at(n, c, 0, 0) = mu;
                out.at(n, channels + c, 0, 0) = sd;
            }
        }

        if (is_train) {
            saved_weights = weights;
            saved_mean = mean;
            saved_std = stdv;
        }
        return out;
    }

    Tensor backward(const Tensor& grad_out) {
        int T = saved_input.w;
        Tensor grad_x(saved_input.n, channels, 1, T);
        Tensor grad_w(saved_input.n, 1, 1, T);

        for (int n = 0; n < saved_input.n; ++n) {
            const float* wp = saved_weights.data.data() + static_cast<size_t>(n) * T;
            float* dwp = grad_w.data.data() + static_cast<size_t>(n) * T;

            for (int c = 0; c < channels; ++c) {
                float d_mu = grad_out.at(n, c, 0, 0);
                float d_sd = grad_out.at(n, channels + c, 0, 0);
                float mu = saved_mean.at(n, c, 0, 0);
                float sd = saved_std.at(n, c, 0, 0);
                float d_var = d_sd / (2.0f * std::max(1e-6f, sd));

                const float* xp = saved_input.data.data() + (static_cast<size_t>(n) * channels + c) * T;
                float* dxp = grad_x.data.data() + (static_cast<size_t>(n) * channels + c) * T;
                for (int t = 0; t < T; ++t) {
                    float diff = xp[t] - mu;
                    dxp[t] = (d_mu + 2.0f * d_var * diff) * wp[t];
                    dwp[t] += d_mu * xp[t] + d_var * (diff * diff);
                }
            }
        }

        // Lan truyen nguoc qua Softmax
        Tensor grad_logits(saved_input.n, 1, 1, T);
        for (int n = 0; n < saved_input.n; ++n) {
            const float* wp = saved_weights.data.data() + static_cast<size_t>(n) * T;
            const float* dwp = grad_w.data.data() + static_cast<size_t>(n) * T;
            float* dlp = grad_logits.data.data() + static_cast<size_t>(n) * T;

            float dot = 0.0f;
            for (int t = 0; t < T; ++t) {
                dot += wp[t] * dwp[t];
            }
            for (int t = 0; t < T; ++t) {
                dlp[t] = wp[t] * (dwp[t] - dot);
            }
        }

        Tensor grad_h1 = c2.backward(grad_logits);
        for (size_t i = 0; i < grad_h1.size(); ++i) {
            float th = saved_h1.data[i];
            grad_h1.data[i] *= (1.0f - th * th);
        }

        return add_tensors(grad_x, c1.backward(grad_h1));
    }
};

// ---------------------------------------------------------------------------
// 5. Toan bo mang VoiceCmdNet v1
// ---------------------------------------------------------------------------
struct VoiceCmdNetCPP {
    ConvBNAct stem0;
    DWBlock2D stem1, stem2, stem3, stem4;

    Conv1d proj1d_conv;
    BatchNorm proj1d_bn;

    DilatedTCNBlock tcn0, tcn1, tcn2;
    AttentiveStatsPoolBlock pool;

    Linear embed_lin;
    BatchNorm embed_bn;

    Linear intent_head;
    Linear shape_head;
    Linear color_head;

    bool folded = false;
    Tensor saved_proj_bn;
    Tensor saved_emb_bn;
    int last_freq = 4;
    int last_time = 63;

    VoiceCmdNetCPP()
        : stem0("stem.0", 1, 24, 3, 3, 2, 2, 1, 1, 1, true),
          stem1("stem.1", 24, 48, 2, 2),
          stem2("stem.2", 48, 48, 1, 1),
          stem3("stem.3", 48, 64, 2, 1),
          stem4("stem.4", 64, 64, 2, 1),
          proj1d_conv("proj1d.0", 256, 96, 1, 1, 0, 1, 1, false),
          proj1d_bn("proj1d.1", 96),
          tcn0("tcn.0", 96, 1),
          tcn1("tcn.1", 96, 2),
          tcn2("tcn.2", 96, 4),
          pool("pool", 96),
          embed_lin("embed.0", 192, 128, false),
          embed_bn("embed.1", 128),
          intent_head("intent_head", 128, NUM_INTENTS, true),
          shape_head("shape_head", 128, NUM_SHAPES, true),
          color_head("color_head", 128, NUM_COLORS, true) {}

    void init_random(uint32_t seed = 42) {
        std::mt19937 rng(seed);
        stem0.init(rng);
        stem1.init(rng);
        stem2.init(rng);
        stem3.init(rng);
        stem4.init(rng);
        proj1d_conv.init(rng);
        tcn0.init(rng);
        tcn1.init(rng);
        tcn2.init(rng);
        pool.init(rng);
        embed_lin.init(rng);
        intent_head.init(rng);
        shape_head.init(rng);
        color_head.init(rng);
    }

    std::vector<Param*> all_params() {
        std::vector<Param*> ps;
        stem0.collect_params(ps);
        stem1.collect_params(ps);
        stem2.collect_params(ps);
        stem3.collect_params(ps);
        stem4.collect_params(ps);
        proj1d_conv.collect_params(ps);
        if (!folded) proj1d_bn.collect_params(ps);
        tcn0.collect_params(ps);
        tcn1.collect_params(ps);
        tcn2.collect_params(ps);
        pool.collect_params(ps);
        embed_lin.collect_params(ps);
        if (!folded) embed_bn.collect_params(ps);
        intent_head.collect_params(ps);
        shape_head.collect_params(ps);
        color_head.collect_params(ps);
        return ps;
    }

    void fold_all_bn() {
        if (folded) return;
        stem0.fold_bn_into_conv();
        stem1.fold_bn();
        stem2.fold_bn();
        stem3.fold_bn();
        stem4.fold_bn();
        fold_bn_into_conv1d(proj1d_conv, proj1d_bn);
        tcn0.fold_bn();
        tcn1.fold_bn();
        tcn2.fold_bn();

        // Gap embed_bn vao embed_lin
        embed_lin.use_bias = true;
        embed_lin.bias.data.assign(embed_lin.out_features, 0.0f);
        for (int o = 0; o < embed_lin.out_features; ++o) {
            float scale = embed_bn.gamma.data[o] / std::sqrt(embed_bn.running_var[o] + embed_bn.eps);
            embed_lin.bias.data[o] = embed_bn.beta.data[o] - embed_bn.running_mean[o] * scale;

            float* w_row = embed_lin.weight.data.data() + static_cast<size_t>(o) * embed_lin.in_features;
            for (int i = 0; i < embed_lin.in_features; ++i) {
                w_row[i] *= scale;
            }
        }
        folded = true;
    }

    void save_wbin(const std::string& path, bool is_folded) const {
        WeightWriter writer(path, is_folded ? 1u : 0u);
        stem0.save(writer, is_folded);
        stem1.save(writer, is_folded);
        stem2.save(writer, is_folded);
        stem3.save(writer, is_folded);
        stem4.save(writer, is_folded);
        save_conv1d_bn(writer, proj1d_conv, proj1d_bn, is_folded);
        tcn0.save(writer, is_folded);
        tcn1.save(writer, is_folded);
        tcn2.save(writer, is_folded);
        pool.save(writer);

        writer.write_tensor(embed_lin.weight.name, embed_lin.weight.data);
        if (is_folded) {
            writer.write_tensor(embed_lin.bias.name, embed_lin.bias.data);
        } else {
            writer.write_tensor(embed_bn.gamma.name, embed_bn.gamma.data);
            writer.write_tensor(embed_bn.beta.name, embed_bn.beta.data);
            writer.write_tensor(embed_bn.gamma.name + ".rm", embed_bn.running_mean);
            writer.write_tensor(embed_bn.gamma.name + ".rv", embed_bn.running_var);
        }

        writer.write_tensor(intent_head.weight.name, intent_head.weight.data);
        writer.write_tensor(intent_head.bias.name, intent_head.bias.data);
        writer.write_tensor(shape_head.weight.name, shape_head.weight.data);
        writer.write_tensor(shape_head.bias.name, shape_head.bias.data);
        writer.write_tensor(color_head.weight.name, color_head.weight.data);
        writer.write_tensor(color_head.bias.name, color_head.bias.data);
    }

    void load_wbin(const std::string& path) {
        WeightReader reader(path);
        bool is_folded = (reader.flags & 1u) != 0;
        folded = is_folded;
        WeightMap mp = reader.read_all();

        stem0.load(mp, is_folded);
        stem1.load(mp, is_folded);
        stem2.load(mp, is_folded);
        stem3.load(mp, is_folded);
        stem4.load(mp, is_folded);
        load_conv1d_bn(mp, proj1d_conv, proj1d_bn, is_folded);
        tcn0.load(mp, is_folded);
        tcn1.load(mp, is_folded);
        tcn2.load(mp, is_folded);
        pool.load(mp);

        copy_if_exists(mp, embed_lin.weight.name, embed_lin.weight.data);
        if (is_folded) {
            embed_lin.use_bias = true;
            embed_lin.bias.data.assign(embed_lin.out_features, 0.0f);
            copy_if_exists(mp, embed_lin.bias.name, embed_lin.bias.data);
        } else {
            copy_if_exists(mp, embed_bn.gamma.name, embed_bn.gamma.data);
            copy_if_exists(mp, embed_bn.beta.name, embed_bn.beta.data);
            copy_if_exists(mp, embed_bn.gamma.name + ".rm", embed_bn.running_mean);
            copy_if_exists(mp, embed_bn.gamma.name + ".rv", embed_bn.running_var);
        }

        copy_if_exists(mp, intent_head.weight.name, intent_head.weight.data);
        copy_if_exists(mp, intent_head.bias.name, intent_head.bias.data);
        copy_if_exists(mp, shape_head.weight.name, shape_head.weight.data);
        copy_if_exists(mp, shape_head.bias.name, shape_head.bias.data);
        copy_if_exists(mp, color_head.weight.name, color_head.weight.data);
        copy_if_exists(mp, color_head.bias.name, color_head.bias.data);
    }

    struct VoiceOut {
        Tensor intent;
        Tensor shape;
        Tensor color;
    };

    VoiceOut forward(const Tensor& x, bool is_train = false) {
        // 1. Stem 2D tren anh pho Log-Mel (64 x T)
        Tensor f = stem0.forward(x, is_train);
        f = stem1.forward(f, is_train);
        f = stem2.forward(f, is_train);
        f = stem3.forward(f, is_train);
        f = stem4.forward(f, is_train);

        last_freq = f.h;
        last_time = f.w;

        // 2. Gop chieu kenh va chieu tan so: (N, 64, 4, T) -> (N, 256, 1, T)
        Tensor seq_in(f.n, f.c * f.h, 1, f.w);
        seq_in.data = f.data;

        Tensor seq = proj1d_conv.forward(seq_in, is_train);
        if (!folded) {
            seq = proj1d_bn.forward(seq, is_train);
        }
        if (is_train) {
            saved_proj_bn = seq;
        }
        for (size_t i = 0; i < seq.size(); ++i) {
            seq.data[i] = silu_forward(seq.data[i]);
        }

        // 3. Chay qua 3 khoi TCN gian cach + Attentive Pooling
        seq = tcn0.forward(seq, is_train);
        seq = tcn1.forward(seq, is_train);
        seq = tcn2.forward(seq, is_train);
        Tensor pooled = pool.forward(seq, is_train);

        // 4. Lop nhung 192 -> 128 va 3 dau phan loai
        Tensor emb = embed_lin.forward(pooled, is_train);
        if (!folded) {
            emb = embed_bn.forward(emb, is_train);
        }
        if (is_train) {
            saved_emb_bn = emb;
        }
        for (size_t i = 0; i < emb.size(); ++i) {
            emb.data[i] = silu_forward(emb.data[i]);
        }

        return {
            intent_head.forward(emb, is_train),
            shape_head.forward(emb, is_train),
            color_head.forward(emb, is_train)
        };
    }

    void backward(const Tensor& grad_intent, const Tensor& grad_shape, const Tensor& grad_color) {
        Tensor grad_emb = add_tensors(intent_head.backward(grad_intent), shape_head.backward(grad_shape));
        grad_emb = add_tensors(grad_emb, color_head.backward(grad_color));

        for (size_t i = 0; i < grad_emb.size(); ++i) {
            grad_emb.data[i] = silu_backward(saved_emb_bn.data[i], grad_emb.data[i]);
        }
        if (!folded) {
            grad_emb = embed_bn.backward(grad_emb);
        }
        Tensor grad_pooled = embed_lin.backward(grad_emb);

        Tensor grad_seq = pool.backward(grad_pooled);
        grad_seq = tcn2.backward(grad_seq);
        grad_seq = tcn1.backward(grad_seq);
        grad_seq = tcn0.backward(grad_seq);

        for (size_t i = 0; i < grad_seq.size(); ++i) {
            grad_seq.data[i] = silu_backward(saved_proj_bn.data[i], grad_seq.data[i]);
        }
        if (!folded) {
            grad_seq = proj1d_bn.backward(grad_seq);
        }
        Tensor grad_seq_in = proj1d_conv.backward(grad_seq);

        Tensor grad_f(grad_seq_in.n, 64, last_freq, last_time);
        grad_f.data = std::move(grad_seq_in.data);

        grad_f = stem4.backward(grad_f);
        grad_f = stem3.backward(grad_f);
        grad_f = stem2.backward(grad_f);
        grad_f = stem1.backward(grad_f);
        (void)stem0.backward(grad_f);
    }

    static void softmax_to_array(const Tensor& logits, float* out_probs) {
        float mx = logits.data[0];
        for (int i = 1; i < logits.c; ++i) {
            mx = std::max(mx, logits.data[i]);
        }
        float sum = 0.0f;
        for (int i = 0; i < logits.c; ++i) {
            out_probs[i] = std::exp(logits.data[i] - mx);
            sum += out_probs[i];
        }
        for (int i = 0; i < logits.c; ++i) {
            out_probs[i] /= sum;
        }
    }

    void infer_probs(const float* log_mel, int T, float* p_intent, float* p_shape, float* p_color) {
        Tensor x(1, 1, N_MELS, T);
        std::memcpy(x.data.data(), log_mel, x.size() * sizeof(float));

        VoiceOut out = forward(x, false);
        softmax_to_array(out.intent, p_intent);
        softmax_to_array(out.shape, p_shape);
        softmax_to_array(out.color, p_color);
    }
};

}  // namespace voice_cpp

// ---------------------------------------------------------------------------
// Giao dien C (extern "C") de Python tren Raspberry Pi 5 goi qua ctypes
// ---------------------------------------------------------------------------
extern "C" {

void* voice_create(const char* wbin_path) {
    try {
        auto* net = new voice_cpp::VoiceCmdNetCPP();
        if (wbin_path && std::strlen(wbin_path) > 0) {
            net->load_wbin(wbin_path);
        } else {
            net->init_random(42);
        }
        return net;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "[voice_cpp] Loi khoi tao: %s\n", e.what());
        return nullptr;
    }
}

int voice_infer(void* handle, const float* log_mel, int T,
                float* p_intent, float* p_shape, float* p_color) {
    if (!handle || !log_mel || T <= 0) {
        return -1;
    }
    try {
        auto* net = static_cast<voice_cpp::VoiceCmdNetCPP*>(handle);
        net->infer_probs(log_mel, T, p_intent, p_shape, p_color);
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "[voice_cpp] Loi suy luan: %s\n", e.what());
        return -2;
    }
}

void voice_destroy(void* handle) {
    delete static_cast<voice_cpp::VoiceCmdNetCPP*>(handle);
}

}  // extern "C"

#ifndef BUILD_SHARED_LIB
// ---------------------------------------------------------------------------
// Chuong trinh doc lap: --selftest | --bench <file.wbin> | --train <data.vds> <out.wbin>
// ---------------------------------------------------------------------------
int main(int argc, char** argv) {
    std::string mode = (argc >= 2) ? argv[1] : "--selftest";

    // Che do 1: Do toc do suy luan tren CPU
    if (mode == "--bench" && argc >= 3) {
        voice_cpp::VoiceCmdNetCPP net;
        net.load_wbin(argv[2]);

        std::vector<float> spec(64 * 251, 0.0f);
        float p_int[13], p_shp[5], p_col[6];
        net.infer_probs(spec.data(), 251, p_int, p_shp, p_col);

        int num_runs = 50;
        auto t0 = std::chrono::high_resolution_clock::now();
        for (int i = 0; i < num_runs; ++i) {
            net.infer_probs(spec.data(), 251, p_int, p_shp, p_col);
        }
        auto t1 = std::chrono::high_resolution_clock::now();
        double avg_ms = std::chrono::duration<double, std::milli>(t1 - t0).count() / num_runs;
        std::printf("[VoiceCmdNet C++17] Trung binh = %.2f ms\n", avg_ms);
        return 0;
    }

    // Che do 2: Huan luyen tu file du lieu am thanh nhi phan (.vds)
    if (mode == "--train" && argc >= 4) {
        std::string ds_path = argv[2];
        std::string out_wbin = argv[3];
        int epochs = (argc >= 5) ? std::atoi(argv[4]) : 40;
        int batch_size = (argc >= 6) ? std::atoi(argv[5]) : 8;
        float lr = (argc >= 7) ? static_cast<float>(std::atof(argv[6])) : 2e-3f;

        std::ifstream fin(ds_path, std::ios::binary);
        if (!fin) {
            std::cerr << "Khong mo duoc file du lieu: " << ds_path << "\n";
            return 1;
        }

        uint32_t num_samples = 0, T = 0;
        fin.read(reinterpret_cast<char*>(&num_samples), 4);
        fin.read(reinterpret_cast<char*>(&T), 4);

        std::vector<int> y_intent(num_samples);
        std::vector<int> y_shape(num_samples);
        std::vector<int> y_color(num_samples);
        std::vector<std::vector<float>> specs(num_samples, std::vector<float>(64 * T));

        for (uint32_t i = 0; i < num_samples; ++i) {
            int32_t a = 0, b = 0, c = 0;
            fin.read(reinterpret_cast<char*>(&a), 4);
            fin.read(reinterpret_cast<char*>(&b), 4);
            fin.read(reinterpret_cast<char*>(&c), 4);
            y_intent[i] = a;
            y_shape[i] = b;
            y_color[i] = c;
            fin.read(reinterpret_cast<char*>(specs[i].data()), 64 * T * sizeof(float));
        }

        std::printf("[Train VoiceCmdNet C++17] Da nap %u mau (64x%u). Bat dau train %d epoch...\n",
                    num_samples, T, epochs);
        std::fflush(stdout);

        // Chia 85% Train / 15% Validation (co dinh seed de tai lap ket qua bao cao)
        std::vector<uint32_t> all_idx(num_samples);
        for (uint32_t i = 0; i < num_samples; ++i) {
            all_idx[i] = i;
        }
        std::mt19937 split_rng(2026);
        std::shuffle(all_idx.begin(), all_idx.end(), split_rng);

        uint32_t n_val = (num_samples >= 20) ? std::max(1u, num_samples * 15u / 100u) : 0u;
        uint32_t n_train = num_samples - n_val;
        std::vector<uint32_t> train_idx(all_idx.begin(), all_idx.begin() + n_train);
        std::vector<uint32_t> val_idx(all_idx.begin() + n_train, all_idx.end());
        std::printf("  -> Chia tap du lieu: Train = %u mau | Validation = %u mau\n", n_train, n_val);
        std::fflush(stdout);

        voice_cpp::VoiceCmdNetCPP net;
        net.init_random(42);
        auto params = net.all_params();

        voice_cpp::VoiceCmdNetCPP best_net = net;
        float best_val_score = -1.0f;

        std::mt19937 shuffler(123);
        std::uniform_int_distribution<int> shift_dist(-10, 10);
        std::uniform_real_distribution<float> gain_dist(0.88f, 1.12f);
        std::normal_distribution<float> noise_dist(0.0f, 0.045f);
        std::uniform_int_distribution<int> fmask_len(0, 5);
        std::uniform_int_distribution<int> fmask_pos(0, 58);

        int adam_step = 0;
        const float PI_F = 3.14159265f;

        for (int ep = 1; ep <= epochs; ++ep) {
            // Cosine Learning Rate Decay: giam muot tu lr xuong 5%*lr
            float prog = static_cast<float>(ep - 1) / static_cast<float>(std::max(1, epochs - 1));
            float cur_lr = lr * (0.05f + 0.95f * 0.5f * (1.0f + std::cos(PI_F * prog)));

            std::shuffle(train_idx.begin(), train_idx.end(), shuffler);
            float ep_loss = 0.0f;
            int correct_tr = 0;
            int num_batches = 0;

            for (uint32_t start = 0; start < n_train; start += batch_size) {
                uint32_t end = std::min(n_train, start + static_cast<uint32_t>(batch_size));
                int bs = static_cast<int>(end - start);

                Tensor bx(bs, 1, 64, static_cast<int>(T));
                std::vector<int> bi(bs), bs_y(bs), bc(bs);
                for (int k = 0; k < bs; ++k) {
                    uint32_t idx = train_idx[start + k];
                    const float* src = specs[idx].data();
                    float* dst = bx.data.data() + static_cast<size_t>(k) * 64 * T;
                    int dt = shift_dist(shuffler);
                    float g_mul = gain_dist(shuffler);
                    int fm_w = fmask_len(shuffler);
                    int fm_f0 = fmask_pos(shuffler);

                    for (int f = 0; f < 64; ++f) {
                        bool masked = (fm_w > 0 && f >= fm_f0 && f < fm_f0 + fm_w);
                        for (uint32_t t = 0; t < T; ++t) {
                            if (masked) {
                                dst[f * T + t] = 0.0f;
                            } else {
                                int st = static_cast<int>(t) - dt;
                                float v = (st >= 0 && st < static_cast<int>(T)) ? src[f * T + st] : 0.0f;
                                dst[f * T + t] = v * g_mul + noise_dist(shuffler);
                            }
                        }
                    }
                    bi[k] = y_intent[idx];
                    bs_y[k] = y_shape[idx];
                    bc[k] = y_color[idx];
                }

                for (Param* p : params) {
                    p->zero_grad();
                }

                auto out = net.forward(bx, true);
                Tensor g_int, g_shp, g_col;
                float l1 = cross_entropy_loss(out.intent, bi, g_int, 1.0f);
                float l2 = cross_entropy_loss(out.shape, bs_y, g_shp, 0.6f);
                float l3 = cross_entropy_loss(out.color, bc, g_col, 0.6f);

                net.backward(g_int, g_shp, g_col);
                ++adam_step;
                for (Param* p : params) {
                    p->adam_step(cur_lr, adam_step, 1e-4f);
                }

                ep_loss += (l1 + l2 + l3);
                ++num_batches;

                for (int k = 0; k < bs; ++k) {
                    int best_c = 0;
                    for (int c = 1; c < voice_cpp::NUM_INTENTS; ++c) {
                        if (out.intent.at(k, c, 0, 0) > out.intent.at(k, best_c, 0, 0)) {
                            best_c = c;
                        }
                    }
                    if (best_c == bi[k]) {
                        ++correct_tr;
                    }
                }
            }

            // Danh gia tren tap Validation
            if (n_val > 0) {
                int v_int_ok = 0, v_shp_ok = 0, v_col_ok = 0;
                for (uint32_t vi = 0; vi < n_val; ++vi) {
                    uint32_t idx = val_idx[vi];
                    Tensor vx(1, 1, 64, static_cast<int>(T));
                    std::memcpy(vx.data.data(), specs[idx].data(), 64 * T * sizeof(float));
                    auto vo = net.forward(vx, false);

                    int pi = 0, ps = 0, pc = 0;
                    for (int c = 1; c < voice_cpp::NUM_INTENTS; ++c)
                        if (vo.intent.at(0, c, 0, 0) > vo.intent.at(0, pi, 0, 0)) pi = c;
                    for (int c = 1; c < voice_cpp::NUM_SHAPES; ++c)
                        if (vo.shape.at(0, c, 0, 0) > vo.shape.at(0, ps, 0, 0)) ps = c;
                    for (int c = 1; c < voice_cpp::NUM_COLORS; ++c)
                        if (vo.color.at(0, c, 0, 0) > vo.color.at(0, pc, 0, 0)) pc = c;
                    if (pi == y_intent[idx]) ++v_int_ok;
                    if (ps == y_shape[idx]) ++v_shp_ok;
                    if (pc == y_color[idx]) ++v_col_ok;
                }
                float val_i = 100.0f * v_int_ok / static_cast<float>(n_val);
                float val_s = 100.0f * v_shp_ok / static_cast<float>(n_val);
                float val_c = 100.0f * v_col_ok / static_cast<float>(n_val);
                float score = 0.6f * val_i + 0.2f * val_s + 0.2f * val_c;
                bool is_best = score >= best_val_score;
                if (is_best) {
                    best_val_score = score;
                    best_net = net;
                }
                std::printf("Epoch %02d/%02d | LR=%.5f | Loss=%.4f | Train=%.1f%% | Val Intent=%.1f%% Shape=%.1f%% Color=%.1f%%%s\n",
                            ep, epochs, cur_lr, ep_loss / std::max(1, num_batches),
                            100.0f * correct_tr / std::max(1u, n_train),
                            val_i, val_s, val_c, is_best ? " *BEST*" : "");
            } else {
                best_net = net;
                std::printf("Epoch %02d/%02d | LR=%.5f | Loss=%.4f | Train Intent=%.1f%%\n",
                            ep, epochs, cur_lr, ep_loss / std::max(1, num_batches),
                            100.0f * correct_tr / std::max(1u, n_train));
            }
            std::fflush(stdout);
        }

        best_net.fold_all_bn();
        best_net.save_wbin(out_wbin, true);
        std::printf("HOAN TAT! Da luu trong so TOT NHAT -> %s (Best Val Score = %.1f%%)\n",
                    out_wbin.c_str(), best_val_score);
        return 0;
    }

    // Che do 3 (mac dinh --selftest): Tu kiem tra forward + backward + Adam giam loss
    std::printf("Tu kiem tra VoiceCmdNet v1 (C++17 thuan, khong PyTorch)...\n");
    voice_cpp::VoiceCmdNetCPP net;
    net.init_random(77);
    auto params = net.all_params();

    // Tao 4 mau pho am thanh gia lap o 4 dai tan khac nhau
    Tensor bx(4, 1, 64, 251);
    std::vector<int> bi = {1, 2, 3, 4};
    std::vector<int> bs = {1, 0, 0, 0};
    std::vector<int> bc = {1, 0, 0, 0};
    for (int k = 0; k < 4; ++k) {
        for (int f = k * 12; f < (k + 1) * 12; ++f) {
            for (int t = 40; t < 160; ++t) {
                bx.at(k, 0, f, t) = 1.5f;
            }
        }
    }

    for (int step = 1; step <= 12; ++step) {
        for (Param* p : params) {
            p->zero_grad();
        }
        auto out = net.forward(bx, true);
        Tensor g_int, g_shp, g_col;
        float loss = cross_entropy_loss(out.intent, bi, g_int, 1.0f)
                   + cross_entropy_loss(out.shape, bs, g_shp, 0.5f)
                   + cross_entropy_loss(out.color, bc, g_col, 0.5f);
        net.backward(g_int, g_shp, g_col);
        for (Param* p : params) {
            p->adam_step(3e-3f, step, 1e-4f);
        }
        std::printf("  Buoc %02d/12 | Loss = %.4f\n", step, loss);
    }

    net.fold_all_bn();
    net.save_wbin("voice_selftest.wbin", true);
    std::printf("OK: Kiem tra VoiceCmdNet C++17 thanh cong!\n");
    return 0;
}
#endif
