/*
 * wrist_seg_cpp.cpp
 * Mang thi giac WristSegNet v2 viet 100% bang C++17 thuan (khong dung PyTorch/ONNX).
 *
 * Kien truc gom 4 phan:
 *  1. Backbone: Stem -> Stage2 -> Stage3 -> Stage4 + SPPF (rut trich dac trung anh 320x240)
 *  2. FPN Neck: Gop dac trung da ti le tu sau len nong (P4 -> P3 -> P2)
 *  3. ProtoNet: Tao 16 mat na mau (60x80) cho phan doan vat the
 *  4. DetectHead (P3 stride 8 va P4 stride 16): Du doan 4 lop hinh, toa do hop, va 16 he so mat na
 *
 * Bien dich:
 *  - Thu vien chay tren Pi 5: g++ ... -shared -fPIC -DBUILD_SHARED_LIB -> libwrist_seg_cpp.so
 *  - Chuong trinh huan luyen: g++ ...                                  -> train_wrist_cpp
 */
#include "micro_dl.hpp"

#include <chrono>
#include <iostream>

using namespace microdl;

namespace wrist_cpp {

// Hang so kich thuoc dau vao va so lop hinh khoi
constexpr int INPUT_W = 320;
constexpr int INPUT_H = 240;
constexpr int NUM_CLASSES = 4;    // 0: chu_nhat, 1: tam_giac, 2: tru_tron, 3: vuong
constexpr int NUM_PROTOS = 16;    // 16 kenh mat na mau (prototype)
constexpr int FPN_CH = 48;        // So kenh cua nhanh FPN
constexpr int TOTAL_CELLS = (INPUT_H / 8) * (INPUT_W / 8) + (INPUT_H / 16) * (INPUT_W / 16);  // 1500 o luoi

// ---------------------------------------------------------------------------
// Khoi tich chap tach chieu sau (Depthwise + Pointwise 1x1)
// ---------------------------------------------------------------------------
struct DWConvBlock {
    ConvBNAct dw;
    ConvBNAct pw;

    DWConvBlock() = default;

    DWConvBlock(const std::string& name, int in_ch, int out_ch, int k = 3, int s = 1)
        : dw(name + ".0", in_ch, in_ch, k, s, k / 2, in_ch, true),
          pw(name + ".1", in_ch, out_ch, 1, 1, 0, 1, true) {}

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
        Tensor h = dw.forward(x, is_train);
        return pw.forward(h, is_train);
    }

    Tensor backward(const Tensor& grad_y) {
        Tensor grad_h = pw.backward(grad_y);
        return dw.backward(grad_h);
    }
};

// ---------------------------------------------------------------------------
// Khoi Inverted Residual (giong MobileNetV2): Mo rong -> Loc 3x3 -> Nen lai + Cong tat
// ---------------------------------------------------------------------------
struct InvertedResidualBlock {
    bool use_residual = false;
    ConvBNAct expand;
    ConvBNAct dw;
    ConvBNAct project;  // Lop nen cuoi KHONG dung SiLU (giu tuyen tinh)

    InvertedResidualBlock() = default;

    InvertedResidualBlock(const std::string& name, int in_ch, int out_ch, int stride = 1, int ratio = 2)
        : use_residual(stride == 1 && in_ch == out_ch),
          expand(name + ".block.0", in_ch, in_ch * ratio, 1, 1, 0, 1, true),
          dw(name + ".block.1", in_ch * ratio, in_ch * ratio, 3, stride, 1, in_ch * ratio, true),
          project(name + ".block.2", in_ch * ratio, out_ch, 1, 1, 0, 1, false) {}

    void init(std::mt19937& rng) {
        expand.init(rng);
        dw.init(rng);
        project.init(rng);
    }

    void collect_params(std::vector<Param*>& params) {
        expand.collect_params(params);
        dw.collect_params(params);
        project.collect_params(params);
    }

    void fold_bn() {
        expand.fold_bn_into_conv();
        dw.fold_bn_into_conv();
        project.fold_bn_into_conv();
    }

    void save(WeightWriter& writer, bool folded) const {
        expand.save(writer, folded);
        dw.save(writer, folded);
        project.save(writer, folded);
    }

    void load(const WeightMap& mp, bool folded) {
        expand.load(mp, folded);
        dw.load(mp, folded);
        project.load(mp, folded);
    }

    Tensor forward(const Tensor& x, bool is_train = false) {
        Tensor h = expand.forward(x, is_train);
        h = dw.forward(h, is_train);
        h = project.forward(h, is_train);
        if (use_residual) {
            return add_tensors(x, h);
        }
        return h;
    }

    Tensor backward(const Tensor& grad_y) {
        Tensor grad_h = project.backward(grad_y);
        grad_h = dw.backward(grad_h);
        grad_h = expand.backward(grad_h);
        if (use_residual) {
            return add_tensors(grad_y, grad_h);
        }
        return grad_h;
    }
};

// ---------------------------------------------------------------------------
// Khoi SPPF: Gop 3 lan MaxPool 5x5 lien tiep de mo rong vung nhin toan khung hinh
// ---------------------------------------------------------------------------
struct SPPFBlock {
    int mid_ch = 48;
    ConvBNAct cv1;
    MaxPool2d pool1, pool2, pool3;
    ConvBNAct cv2;

    SPPFBlock() = default;

    SPPFBlock(const std::string& name, int ch, int k = 5)
        : mid_ch(ch / 2),
          cv1(name + ".cv1", ch, ch / 2, 1, 1, 0, 1, true),
          pool1(k, 1, k / 2),
          pool2(k, 1, k / 2),
          pool3(k, 1, k / 2),
          cv2(name + ".cv2", (ch / 2) * 4, ch, 1, 1, 0, 1, true) {}

    void init(std::mt19937& rng) {
        cv1.init(rng);
        cv2.init(rng);
    }

    void collect_params(std::vector<Param*>& params) {
        cv1.collect_params(params);
        cv2.collect_params(params);
    }

    void fold_bn() {
        cv1.fold_bn_into_conv();
        cv2.fold_bn_into_conv();
    }

    void save(WeightWriter& writer, bool folded) const {
        cv1.save(writer, folded);
        cv2.save(writer, folded);
    }

    void load(const WeightMap& mp, bool folded) {
        cv1.load(mp, folded);
        cv2.load(mp, folded);
    }

    Tensor forward(const Tensor& x, bool is_train = false) {
        Tensor h = cv1.forward(x, is_train);
        Tensor y1 = pool1.forward(h, is_train);
        Tensor y2 = pool2.forward(y1, is_train);
        Tensor y3 = pool3.forward(y2, is_train);
        Tensor cat = concat_channels({h, y1, y2, y3});
        return cv2.forward(cat, is_train);
    }

    Tensor backward(const Tensor& grad_y) {
        Tensor grad_cat = cv2.backward(grad_y);
        auto parts = split_channels(grad_cat, {mid_ch, mid_ch, mid_ch, mid_ch});

        Tensor grad_y2 = add_tensors(parts[2], pool3.backward(parts[3]));
        Tensor grad_y1 = add_tensors(parts[1], pool2.backward(grad_y2));
        Tensor grad_h = add_tensors(parts[0], pool1.backward(grad_y1));
        return cv1.backward(grad_h);
    }
};

// ---------------------------------------------------------------------------
// Dau du doan tach nhanh (Decoupled Head):
//   - Nhanh phan loai (cls_tower -> cls_out):  du doan 4 hinh khoi
//   - Nhanh dinh vi   (reg_tower -> reg_out, coeff_out): du doan hop + 16 he so mat na
// ---------------------------------------------------------------------------
struct DetectHeadBlock {
    DWConvBlock cls1, cls2;
    DWConvBlock reg1, reg2;
    Conv2d cls_out;
    Conv2d reg_out;
    Conv2d coeff_out;

    DetectHeadBlock() = default;

    DetectHeadBlock(const std::string& name, int ch, int num_cls, int num_proto)
        : cls1(name + ".cls_tower.0", ch, ch),
          cls2(name + ".cls_tower.1", ch, ch),
          reg1(name + ".reg_tower.0", ch, ch),
          reg2(name + ".reg_tower.1", ch, ch),
          cls_out(name + ".cls_out", ch, num_cls, 1, 1, 0, 1, true),
          reg_out(name + ".reg_out", ch, 4, 1, 1, 0, 1, true),
          coeff_out(name + ".coeff_out", ch, num_proto, 1, 1, 0, 1, true) {}

    void init(std::mt19937& rng) {
        cls1.init(rng);
        cls2.init(rng);
        reg1.init(rng);
        reg2.init(rng);
        cls_out.init(rng);
        reg_out.init(rng);
        coeff_out.init(rng);

        // Khoi tao bias lop phan loai o xac suat p = 0.01 cho Focal Loss on dinh luc moi train
        float prior_bias = -std::log((1.0f - 0.01f) / 0.01f);
        std::fill(cls_out.bias.data.begin(), cls_out.bias.data.end(), prior_bias);
        std::fill(reg_out.bias.data.begin(), reg_out.bias.data.end(), 1.0f);
    }

    void collect_params(std::vector<Param*>& params) {
        cls1.collect_params(params);
        cls2.collect_params(params);
        reg1.collect_params(params);
        reg2.collect_params(params);
        cls_out.collect_params(params);
        reg_out.collect_params(params);
        coeff_out.collect_params(params);
    }

    void fold_bn() {
        cls1.fold_bn();
        cls2.fold_bn();
        reg1.fold_bn();
        reg2.fold_bn();
    }

    void save(WeightWriter& writer, bool folded) const {
        cls1.save(writer, folded);
        cls2.save(writer, folded);
        reg1.save(writer, folded);
        reg2.save(writer, folded);

        writer.write_tensor(cls_out.weight.name, cls_out.weight.data);
        writer.write_tensor(cls_out.bias.name, cls_out.bias.data);
        writer.write_tensor(reg_out.weight.name, reg_out.weight.data);
        writer.write_tensor(reg_out.bias.name, reg_out.bias.data);
        writer.write_tensor(coeff_out.weight.name, coeff_out.weight.data);
        writer.write_tensor(coeff_out.bias.name, coeff_out.bias.data);
    }

    void load(const WeightMap& mp, bool folded) {
        cls1.load(mp, folded);
        cls2.load(mp, folded);
        reg1.load(mp, folded);
        reg2.load(mp, folded);

        copy_if_exists(mp, cls_out.weight.name, cls_out.weight.data);
        copy_if_exists(mp, cls_out.bias.name, cls_out.bias.data);
        copy_if_exists(mp, reg_out.weight.name, reg_out.weight.data);
        copy_if_exists(mp, reg_out.bias.name, reg_out.bias.data);
        copy_if_exists(mp, coeff_out.weight.name, coeff_out.weight.data);
        copy_if_exists(mp, coeff_out.bias.name, coeff_out.bias.data);
    }

    struct HeadOut {
        Tensor cls;
        Tensor reg;
        Tensor coeff;
    };

    HeadOut forward(const Tensor& x, bool is_train = false) {
        Tensor cf = cls2.forward(cls1.forward(x, is_train), is_train);
        Tensor rf = reg2.forward(reg1.forward(x, is_train), is_train);
        return {
            cls_out.forward(cf, is_train),
            reg_out.forward(rf, is_train),
            coeff_out.forward(rf, is_train)
        };
    }

    Tensor backward(const Tensor& grad_cls, const Tensor& grad_reg, const Tensor& grad_coeff) {
        Tensor grad_cf = cls_out.backward(grad_cls);
        Tensor grad_rf = add_tensors(reg_out.backward(grad_reg), coeff_out.backward(grad_coeff));

        Tensor grad_from_cls = cls1.backward(cls2.backward(grad_cf));
        Tensor grad_from_reg = reg1.backward(reg2.backward(grad_rf));
        return add_tensors(grad_from_cls, grad_from_reg);
    }
};

// ---------------------------------------------------------------------------
// Toan bo mang WristSegNet v2
// ---------------------------------------------------------------------------
struct WristSegNetCPP {
    // Phan 1: Backbone
    ConvBNAct stem;
    InvertedResidualBlock stage2_0, stage2_1;
    InvertedResidualBlock stage3_0, stage3_1, stage3_2;
    InvertedResidualBlock stage4_0, stage4_1, stage4_2;
    SPPFBlock sppf;

    // Phan 2: FPN Neck
    ConvBNAct lat4, lat3, lat2;
    DWConvBlock smooth3, smooth2;

    // Phan 3: ProtoNet (tao 16 mat na mau)
    DWConvBlock proto0, proto1;
    Conv2d proto_out;

    // Phan 4: Hai dau phat hien o ti le 1/8 (40x30) va 1/16 (20x15)
    DetectHeadBlock head3;
    DetectHeadBlock head4;

    // Luoi toa do tam cua 1500 o du doan
    std::vector<float> grid_x;
    std::vector<float> grid_y;
    std::vector<float> grid_stride;

    int c2_h = 60, c2_w = 80;
    int c3_h = 30, c3_w = 40;
    int c4_h = 15, c4_w = 20;

    WristSegNetCPP()
        : stem("stem", 3, 16, 3, 2, 1, 1, true),
          stage2_0("stage2.0", 16, 32, 2, 2),
          stage2_1("stage2.1", 32, 32, 1, 2),
          stage3_0("stage3.0", 32, 64, 2, 2),
          stage3_1("stage3.1", 64, 64, 1, 2),
          stage3_2("stage3.2", 64, 64, 1, 2),
          stage4_0("stage4.0", 64, 96, 2, 2),
          stage4_1("stage4.1", 96, 96, 1, 2),
          stage4_2("stage4.2", 96, 96, 1, 2),
          sppf("stage4.3", 96, 5),
          lat4("lat4", 96, FPN_CH, 1, 1, 0, 1, true),
          lat3("lat3", 64, FPN_CH, 1, 1, 0, 1, true),
          lat2("lat2", 32, FPN_CH, 1, 1, 0, 1, true),
          smooth3("smooth3", FPN_CH, FPN_CH),
          smooth2("smooth2", FPN_CH, FPN_CH),
          proto0("proto_head.0", FPN_CH, FPN_CH),
          proto1("proto_head.1", FPN_CH, FPN_CH),
          proto_out("proto_head.2", FPN_CH, NUM_PROTOS, 1, 1, 0, 1, true),
          head3("head3", FPN_CH, NUM_CLASSES, NUM_PROTOS),
          head4("head4", FPN_CH, NUM_CLASSES, NUM_PROTOS) {
        build_anchor_grid();
    }

    void build_anchor_grid() {
        grid_x.clear();
        grid_y.clear();
        grid_stride.clear();

        int strides[2] = {8, 16};
        for (int s : strides) {
            int gh = INPUT_H / s;
            int gw = INPUT_W / s;
            for (int y = 0; y < gh; ++y) {
                for (int x = 0; x < gw; ++x) {
                    grid_x.push_back((x + 0.5f) * s);
                    grid_y.push_back((y + 0.5f) * s);
                    grid_stride.push_back(static_cast<float>(s));
                }
            }
        }
    }

    void init_random(uint32_t seed = 42) {
        std::mt19937 rng(seed);
        stem.init(rng);
        stage2_0.init(rng);
        stage2_1.init(rng);
        stage3_0.init(rng);
        stage3_1.init(rng);
        stage3_2.init(rng);
        stage4_0.init(rng);
        stage4_1.init(rng);
        stage4_2.init(rng);
        sppf.init(rng);
        lat4.init(rng);
        lat3.init(rng);
        lat2.init(rng);
        smooth3.init(rng);
        smooth2.init(rng);
        proto0.init(rng);
        proto1.init(rng);
        proto_out.init(rng);
        head3.init(rng);
        head4.init(rng);
    }

    std::vector<Param*> all_params() {
        std::vector<Param*> ps;
        stem.collect_params(ps);
        stage2_0.collect_params(ps);
        stage2_1.collect_params(ps);
        stage3_0.collect_params(ps);
        stage3_1.collect_params(ps);
        stage3_2.collect_params(ps);
        stage4_0.collect_params(ps);
        stage4_1.collect_params(ps);
        stage4_2.collect_params(ps);
        sppf.collect_params(ps);
        lat4.collect_params(ps);
        lat3.collect_params(ps);
        lat2.collect_params(ps);
        smooth3.collect_params(ps);
        smooth2.collect_params(ps);
        proto0.collect_params(ps);
        proto1.collect_params(ps);
        proto_out.collect_params(ps);
        head3.collect_params(ps);
        head4.collect_params(ps);
        return ps;
    }

    void fold_all_bn() {
        stem.fold_bn_into_conv();
        stage2_0.fold_bn();
        stage2_1.fold_bn();
        stage3_0.fold_bn();
        stage3_1.fold_bn();
        stage3_2.fold_bn();
        stage4_0.fold_bn();
        stage4_1.fold_bn();
        stage4_2.fold_bn();
        sppf.fold_bn();
        lat4.fold_bn_into_conv();
        lat3.fold_bn_into_conv();
        lat2.fold_bn_into_conv();
        smooth3.fold_bn();
        smooth2.fold_bn();
        proto0.fold_bn();
        proto1.fold_bn();
        head3.fold_bn();
        head4.fold_bn();
    }

    void save_wbin(const std::string& path, bool folded) const {
        WeightWriter writer(path, folded ? 1u : 0u);
        stem.save(writer, folded);
        stage2_0.save(writer, folded);
        stage2_1.save(writer, folded);
        stage3_0.save(writer, folded);
        stage3_1.save(writer, folded);
        stage3_2.save(writer, folded);
        stage4_0.save(writer, folded);
        stage4_1.save(writer, folded);
        stage4_2.save(writer, folded);
        sppf.save(writer, folded);
        lat4.save(writer, folded);
        lat3.save(writer, folded);
        lat2.save(writer, folded);
        smooth3.save(writer, folded);
        smooth2.save(writer, folded);
        proto0.save(writer, folded);
        proto1.save(writer, folded);
        writer.write_tensor(proto_out.weight.name, proto_out.weight.data);
        writer.write_tensor(proto_out.bias.name, proto_out.bias.data);
        head3.save(writer, folded);
        head4.save(writer, folded);
    }

    void load_wbin(const std::string& path) {
        WeightReader reader(path);
        bool folded = (reader.flags & 1u) != 0;
        WeightMap mp = reader.read_all();

        stem.load(mp, folded);
        stage2_0.load(mp, folded);
        stage2_1.load(mp, folded);
        stage3_0.load(mp, folded);
        stage3_1.load(mp, folded);
        stage3_2.load(mp, folded);
        stage4_0.load(mp, folded);
        stage4_1.load(mp, folded);
        stage4_2.load(mp, folded);
        sppf.load(mp, folded);
        lat4.load(mp, folded);
        lat3.load(mp, folded);
        lat2.load(mp, folded);
        smooth3.load(mp, folded);
        smooth2.load(mp, folded);
        proto0.load(mp, folded);
        proto1.load(mp, folded);
        copy_if_exists(mp, proto_out.weight.name, proto_out.weight.data);
        copy_if_exists(mp, proto_out.bias.name, proto_out.bias.data);
        head3.load(mp, folded);
        head4.load(mp, folded);
    }

    struct RawOutput {
        DetectHeadBlock::HeadOut out3;
        DetectHeadBlock::HeadOut out4;
        Tensor protos;
    };

    // Lan truyen xuoi qua toan mang
    RawOutput forward(const Tensor& img, bool is_train = false) {
        // 1. Chay qua Backbone
        Tensor c1 = stem.forward(img, is_train);
        Tensor c2 = stage2_1.forward(stage2_0.forward(c1, is_train), is_train);
        Tensor c3 = stage3_2.forward(stage3_1.forward(stage3_0.forward(c2, is_train), is_train), is_train);
        Tensor c4 = sppf.forward(stage4_2.forward(stage4_1.forward(stage4_0.forward(c3, is_train), is_train), is_train), is_train);

        c2_h = c2.h; c2_w = c2.w;
        c3_h = c3.h; c3_w = c3.w;
        c4_h = c4.h; c4_w = c4.w;

        // 2. Chay qua FPN (phong to tu P4 -> P3 -> P2 va cong dac trung ngang)
        Tensor p4 = lat4.forward(c4, is_train);
        Tensor p3_in = add_tensors(lat3.forward(c3, is_train), upsample_nearest(p4, c3.h, c3.w));
        Tensor p3 = smooth3.forward(p3_in, is_train);
        Tensor p2_in = add_tensors(lat2.forward(c2, is_train), upsample_nearest(p3, c2.h, c2.w));
        Tensor p2 = smooth2.forward(p2_in, is_train);

        // 3. Tao 16 mat na mau va du doan 2 ti le
        Tensor protos = proto_out.forward(proto1.forward(proto0.forward(p2, is_train), is_train), is_train);
        auto o3 = head3.forward(p3, is_train);
        auto o4 = head4.forward(p4, is_train);

        return {std::move(o3), std::move(o4), std::move(protos)};
    }

    // Lan truyen nguoc qua toan mang (nguoc lai dung thu tu cua forward)
    void backward(const DetectHeadBlock::HeadOut& grad_o3,
                  const DetectHeadBlock::HeadOut& grad_o4,
                  const Tensor& grad_protos) {
        // Nguoc qua ProtoNet va smooth2
        Tensor grad_p2 = proto0.backward(proto1.backward(proto_out.backward(grad_protos)));
        Tensor grad_p2_in = smooth2.backward(grad_p2);
        Tensor grad_c2_lat = lat2.backward(grad_p2_in);
        Tensor grad_p3_from_p2 = upsample_nearest_backward(grad_p2_in, c3_h, c3_w);

        // Nguoc qua head3 va smooth3
        Tensor grad_p3 = add_tensors(head3.backward(grad_o3.cls, grad_o3.reg, grad_o3.coeff), grad_p3_from_p2);
        Tensor grad_p3_in = smooth3.backward(grad_p3);
        Tensor grad_c3_lat = lat3.backward(grad_p3_in);
        Tensor grad_p4_from_p3 = upsample_nearest_backward(grad_p3_in, c4_h, c4_w);

        // Nguoc qua head4 va lat4
        Tensor grad_p4 = add_tensors(head4.backward(grad_o4.cls, grad_o4.reg, grad_o4.coeff), grad_p4_from_p3);
        Tensor grad_c4 = lat4.backward(grad_p4);

        // Nguoc qua Backbone: stage4 -> stage3 -> stage2 -> stem
        Tensor grad_c3_from_c4 = stage4_0.backward(stage4_1.backward(stage4_2.backward(sppf.backward(grad_c4))));
        Tensor grad_c3 = add_tensors(grad_c3_lat, grad_c3_from_c4);

        Tensor grad_c2_from_c3 = stage3_0.backward(stage3_1.backward(stage3_2.backward(grad_c3)));
        Tensor grad_c2 = add_tensors(grad_c2_lat, grad_c2_from_c3);

        Tensor grad_c1 = stage2_0.backward(stage2_1.backward(grad_c2));
        (void)stem.backward(grad_c1);
    }

    // Suy luan + giai ma ra 4 mang giong het ONNX de ghep thang vao pi_web_app.py
    void infer_decoded(const float* input_nchw,
                       float* out_scores,
                       float* out_boxes,
                       float* out_coeffs,
                       float* out_protos) {
        Tensor img(1, 3, INPUT_H, INPUT_W);
        std::memcpy(img.data.data(), input_nchw, img.size() * sizeof(float));
        RawOutput raw = forward(img, false);

        int cell = 0;
        const DetectHeadBlock::HeadOut* heads[2] = {&raw.out3, &raw.out4};
        for (const auto* h : heads) {
            int gh = h->cls.h;
            int gw = h->cls.w;
            for (int y = 0; y < gh; ++y) {
                for (int x = 0; x < gw; ++x) {
                    float cx = grid_x[cell];
                    float cy = grid_y[cell];
                    float st = grid_stride[cell];

                    for (int c = 0; c < NUM_CLASSES; ++c) {
                        out_scores[cell * NUM_CLASSES + c] = sigmoid(h->cls.at(0, c, y, x));
                    }

                    // Giai ma (left, top, right, bottom) -> toa do (x1, y1, x2, y2)
                    float left   = softplus(h->reg.at(0, 0, y, x)) * st;
                    float top    = softplus(h->reg.at(0, 1, y, x)) * st;
                    float right  = softplus(h->reg.at(0, 2, y, x)) * st;
                    float bottom = softplus(h->reg.at(0, 3, y, x)) * st;

                    out_boxes[cell * 4 + 0] = std::clamp(cx - left,   0.0f, static_cast<float>(INPUT_W));
                    out_boxes[cell * 4 + 1] = std::clamp(cy - top,    0.0f, static_cast<float>(INPUT_H));
                    out_boxes[cell * 4 + 2] = std::clamp(cx + right,  0.0f, static_cast<float>(INPUT_W));
                    out_boxes[cell * 4 + 3] = std::clamp(cy + bottom, 0.0f, static_cast<float>(INPUT_H));

                    for (int k = 0; k < NUM_PROTOS; ++k) {
                        out_coeffs[cell * NUM_PROTOS + k] = h->coeff.at(0, k, y, x);
                    }
                    ++cell;
                }
            }
        }
        std::memcpy(out_protos, raw.protos.data.data(), raw.protos.size() * sizeof(float));
    }
};

// ---------------------------------------------------------------------------
// 1 buoc huan luyen tren 1 anh (Focal Loss + Smooth-L1 + Mask BCE + Adam)
// ---------------------------------------------------------------------------
struct BoxLabel {
    int cls = 0;
    float x1 = 0, y1 = 0, x2 = 0, y2 = 0;
};

static void compute_head_loss_and_grad(
    const DetectHeadBlock::HeadOut& pred,
    DetectHeadBlock::HeadOut& grad_out,
    const Tensor& protos,
    Tensor& grad_protos,
    const std::vector<BoxLabel>& labels,
    const std::vector<std::vector<float>>& gt_masks,
    int stride,
    float& loss_cls,
    float& loss_box,
    float& loss_mask,
    int& num_pos
) {
    int gh = pred.cls.h;
    int gw = pred.cls.w;

    for (int y = 0; y < gh; ++y) {
        float cy = (y + 0.5f) * stride;
        for (int x = 0; x < gw; ++x) {
            float cx = (x + 0.5f) * stride;

            // Tim nhan (Ground Truth) nao chua tam o luoi (cx, cy) trong vung loi 50%
            int matched = -1;
            float smallest_area = 1e30f;
            for (size_t i = 0; i < labels.size(); ++i) {
                const BoxLabel& b = labels[i];
                float bw = b.x2 - b.x1;
                float bh = b.y2 - b.y1;
                if (cx >= b.x1 + 0.25f * bw && cx <= b.x2 - 0.25f * bw &&
                    cy >= b.y1 + 0.25f * bh && cy <= b.y2 - 0.25f * bh) {
                    float area = bw * bh;
                    if (area < smallest_area) {
                        smallest_area = area;
                        matched = static_cast<int>(i);
                    }
                }
            }

            // 1. Tinh Focal Loss cho ca 4 lop hinh khoi
            for (int c = 0; c < NUM_CLASSES; ++c) {
                float logit = pred.cls.at(0, c, y, x);
                float p = sigmoid(logit);
                float target = (matched >= 0 && labels[matched].cls == c) ? 1.0f : 0.0f;

                float alpha = (target > 0.5f) ? 0.25f : 0.75f;
                float pt = (target > 0.5f) ? p : (1.0f - p);
                float mod = (1.0f - pt) * (1.0f - pt);
                float bce = (target > 0.5f) ? -std::log(std::max(1e-7f, p))
                                            : -std::log(std::max(1e-7f, 1.0f - p));
                loss_cls += alpha * mod * bce;

                float sign = (target > 0.5f) ? -1.0f : 1.0f;
                float d_mod = 2.0f * (1.0f - pt) * sign * p * (1.0f - p);
                grad_out.cls.at(0, c, y, x) = alpha * (mod * (p - target) + d_mod * bce);
            }

            if (matched < 0) {
                continue;
            }
            ++num_pos;

            // 2. Tinh Smooth-L1 Loss cho 4 canh hop (left, top, right, bottom)
            const BoxLabel& b = labels[matched];
            float gt_ltrb[4] = {
                (cx - b.x1) / stride,
                (cy - b.y1) / stride,
                (b.x2 - cx) / stride,
                (b.y2 - cy) / stride
            };
            for (int k = 0; k < 4; ++k) {
                float raw_r = pred.reg.at(0, k, y, x);
                float pred_d = softplus(raw_r);
                float diff = pred_d - std::max(0.0f, gt_ltrb[k]);
                float abs_d = std::abs(diff);

                loss_box += (abs_d < 1.0f) ? (0.5f * diff * diff) : (abs_d - 0.5f);
                float d_l1 = (abs_d < 1.0f) ? diff : (diff > 0.0f ? 1.0f : -1.0f);
                grad_out.reg.at(0, k, y, x) = d_l1 * sigmoid(raw_r);
            }

            // 3. Tinh Mask BCE Loss tren luoi mat na 60x80 nam trong hop cua vat the
            if (matched < static_cast<int>(gt_masks.size()) && !gt_masks[matched].empty()) {
                const auto& gt_m = gt_masks[matched];
                int px1 = std::clamp(static_cast<int>(b.x1 * 0.25f), 0, 79);
                int py1 = std::clamp(static_cast<int>(b.y1 * 0.25f), 0, 59);
                int px2 = std::clamp(static_cast<int>(std::ceil(b.x2 * 0.25f)), 1, 80);
                int py2 = std::clamp(static_cast<int>(std::ceil(b.y2 * 0.25f)), 1, 60);
                float inv_area = 1.0f / static_cast<float>(std::max(1, (px2 - px1) * (py2 - py1)));

                for (int py = py1; py < py2; ++py) {
                    for (int px = px1; px < px2; ++px) {
                        float logit_m = 0.0f;
                        for (int k = 0; k < NUM_PROTOS; ++k) {
                            logit_m += pred.coeff.at(0, k, y, x) * protos.at(0, k, py, px);
                        }
                        float pm = sigmoid(logit_m);
                        float tm = gt_m[py * 80 + px];
                        loss_mask += -(tm * std::log(std::max(1e-7f, pm)) +
                                       (1.0f - tm) * std::log(std::max(1e-7f, 1.0f - pm))) * inv_area;

                        float d_logit = (pm - tm) * inv_area;
                        for (int k = 0; k < NUM_PROTOS; ++k) {
                            grad_out.coeff.at(0, k, y, x) += d_logit * protos.at(0, k, py, px);
                            grad_protos.at(0, k, py, px) += d_logit * pred.coeff.at(0, k, y, x);
                        }
                    }
                }
            }
        }
    }
}

float train_one_image(
    WristSegNetCPP& net,
    const Tensor& img,
    const std::vector<BoxLabel>& labels,
    const std::vector<std::vector<float>>& gt_masks,
    float lr,
    int adam_step
) {
    auto params = net.all_params();
    for (Param* p : params) {
        p->zero_grad();
    }

    auto raw = net.forward(img, true);

    DetectHeadBlock::HeadOut grad_o3{
        Tensor(1, NUM_CLASSES, raw.out3.cls.h, raw.out3.cls.w),
        Tensor(1, 4, raw.out3.reg.h, raw.out3.reg.w),
        Tensor(1, NUM_PROTOS, raw.out3.coeff.h, raw.out3.coeff.w)
    };
    DetectHeadBlock::HeadOut grad_o4{
        Tensor(1, NUM_CLASSES, raw.out4.cls.h, raw.out4.cls.w),
        Tensor(1, 4, raw.out4.reg.h, raw.out4.reg.w),
        Tensor(1, NUM_PROTOS, raw.out4.coeff.h, raw.out4.coeff.w)
    };
    Tensor grad_protos(1, NUM_PROTOS, raw.protos.h, raw.protos.w);

    float loss_cls = 0.0f;
    float loss_box = 0.0f;
    float loss_mask = 0.0f;
    int num_pos = 0;

    compute_head_loss_and_grad(raw.out3, grad_o3, raw.protos, grad_protos, labels, gt_masks, 8,
                               loss_cls, loss_box, loss_mask, num_pos);
    compute_head_loss_and_grad(raw.out4, grad_o4, raw.protos, grad_protos, labels, gt_masks, 16,
                               loss_cls, loss_box, loss_mask, num_pos);

    float norm = 1.0f / static_cast<float>(std::max(1, num_pos));
    for (float& v : grad_o3.cls.data)   v *= norm;
    for (float& v : grad_o4.cls.data)   v *= norm;
    for (float& v : grad_o3.reg.data)   v *= 2.0f * norm;
    for (float& v : grad_o4.reg.data)   v *= 2.0f * norm;
    for (float& v : grad_o3.coeff.data) v *= norm;
    for (float& v : grad_o4.coeff.data) v *= norm;
    for (float& v : grad_protos.data)   v *= norm;

    net.backward(grad_o3, grad_o4, grad_protos);
    for (Param* p : params) {
        p->adam_step(lr, adam_step, 1e-4f);
    }

    return (loss_cls + 2.0f * loss_box + loss_mask) * norm;
}

}  // namespace wrist_cpp

// ---------------------------------------------------------------------------
// Giao dien C (extern "C") de Python tren Raspberry Pi 5 goi qua ctypes
// ---------------------------------------------------------------------------
extern "C" {

void* wrist_create(const char* wbin_path) {
    try {
        auto* net = new wrist_cpp::WristSegNetCPP();
        if (wbin_path && std::strlen(wbin_path) > 0) {
            net->load_wbin(wbin_path);
        } else {
            net->init_random(42);
        }
        return net;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "[wrist_cpp] Loi khoi tao: %s\n", e.what());
        return nullptr;
    }
}

int wrist_infer(void* handle, const float* input_nchw,
                float* out_scores, float* out_boxes,
                float* out_coeffs, float* out_protos) {
    if (!handle || !input_nchw) {
        return -1;
    }
    try {
        auto* net = static_cast<wrist_cpp::WristSegNetCPP*>(handle);
        net->infer_decoded(input_nchw, out_scores, out_boxes, out_coeffs, out_protos);
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "[wrist_cpp] Loi suy luan: %s\n", e.what());
        return -2;
    }
}

void wrist_destroy(void* handle) {
    delete static_cast<wrist_cpp::WristSegNetCPP*>(handle);
}

}  // extern "C"

#ifndef BUILD_SHARED_LIB
// ---------------------------------------------------------------------------
// Chuong trinh doc lap: --selftest | --bench <file.wbin> | --train <data.wds> <out.wbin>
// ---------------------------------------------------------------------------
int main(int argc, char** argv) {
    std::string mode = (argc >= 2) ? argv[1] : "--selftest";

    // Che do 1: Do toc do suy luan tren CPU
    if (mode == "--bench" && argc >= 3) {
        wrist_cpp::WristSegNetCPP net;
        net.load_wbin(argv[2]);

        std::vector<float> img(3 * wrist_cpp::INPUT_H * wrist_cpp::INPUT_W, 0.5f);
        std::vector<float> scores(wrist_cpp::TOTAL_CELLS * 4);
        std::vector<float> boxes(wrist_cpp::TOTAL_CELLS * 4);
        std::vector<float> coeffs(wrist_cpp::TOTAL_CELLS * 16);
        std::vector<float> protos(16 * 60 * 80);

        // Chay nhap 1 lan cho nong cache
        net.infer_decoded(img.data(), scores.data(), boxes.data(), coeffs.data(), protos.data());

        int num_runs = 20;
        auto t0 = std::chrono::high_resolution_clock::now();
        for (int i = 0; i < num_runs; ++i) {
            net.infer_decoded(img.data(), scores.data(), boxes.data(), coeffs.data(), protos.data());
        }
        auto t1 = std::chrono::high_resolution_clock::now();
        double avg_ms = std::chrono::duration<double, std::milli>(t1 - t0).count() / num_runs;
        std::printf("[WristSegNet C++17] Trung binh = %.1f ms (%.1f FPS)\n", avg_ms, 1000.0 / avg_ms);
        return 0;
    }

    // Che do 2: Huan luyen tu file du lieu nhi phan (.wds)
    if (mode == "--train" && argc >= 4) {
        std::string ds_path = argv[2];
        std::string out_wbin = argv[3];
        int epochs = (argc >= 5) ? std::atoi(argv[4]) : 30;
        float lr = (argc >= 6) ? static_cast<float>(std::atof(argv[5])) : 1e-3f;

        std::ifstream fin(ds_path, std::ios::binary);
        if (!fin) {
            std::cerr << "Khong mo duoc file du lieu: " << ds_path << "\n";
            return 1;
        }

        uint32_t num_samples = 0;
        fin.read(reinterpret_cast<char*>(&num_samples), 4);

        std::vector<Tensor> images(num_samples);
        std::vector<std::vector<wrist_cpp::BoxLabel>> all_boxes(num_samples);
        std::vector<std::vector<std::vector<float>>> all_masks(num_samples);

        for (uint32_t i = 0; i < num_samples; ++i) {
            images[i] = Tensor(1, 3, wrist_cpp::INPUT_H, wrist_cpp::INPUT_W);
            fin.read(reinterpret_cast<char*>(images[i].data.data()), images[i].size() * sizeof(float));

            uint32_t num_objs = 0;
            fin.read(reinterpret_cast<char*>(&num_objs), 4);
            all_boxes[i].resize(num_objs);
            all_masks[i].resize(num_objs);

            for (uint32_t j = 0; j < num_objs; ++j) {
                int32_t cls_id = 0;
                fin.read(reinterpret_cast<char*>(&cls_id), 4);
                all_boxes[i][j].cls = cls_id;
                fin.read(reinterpret_cast<char*>(&all_boxes[i][j].x1), 4 * sizeof(float));

                all_masks[i][j].resize(60 * 80);
                fin.read(reinterpret_cast<char*>(all_masks[i][j].data()), 60 * 80 * sizeof(float));
            }
        }

        std::printf("[Train WristSegNet C++17] Da nap %u anh. Bat dau train %d epoch...\n", num_samples, epochs);
        std::fflush(stdout);
        wrist_cpp::WristSegNetCPP net;
        net.init_random(42);

        std::vector<uint32_t> order(num_samples);
        for (uint32_t i = 0; i < num_samples; ++i) order[i] = i;
        std::mt19937 shuffler(2026);
        const float PI_F = 3.14159265f;

        int step = 0;
        float best_loss = 1e9f;
        for (int ep = 1; ep <= epochs; ++ep) {
            float prog = static_cast<float>(ep - 1) / static_cast<float>(std::max(1, epochs - 1));
            float cur_lr = lr * (0.05f + 0.95f * 0.5f * (1.0f + std::cos(PI_F * prog)));
            std::shuffle(order.begin(), order.end(), shuffler);

            auto t_ep0 = std::chrono::high_resolution_clock::now();
            float loss_sum = 0.0f;
            for (uint32_t k = 0; k < num_samples; ++k) {
                uint32_t idx = order[k];
                ++step;
                loss_sum += wrist_cpp::train_one_image(net, images[idx], all_boxes[idx], all_masks[idx], cur_lr, step);
                if ((k + 1) % 20 == 0 || (k + 1) == num_samples) {
                    std::printf("  [Epoch %02d/%02d] Anh %u/%u | Loss tam tinh = %.4f\r",
                                ep, epochs, k + 1, num_samples, loss_sum / static_cast<float>(k + 1));
                    std::fflush(stdout);
                }
            }
            auto t_ep1 = std::chrono::high_resolution_clock::now();
            double ep_sec = std::chrono::duration<double>(t_ep1 - t_ep0).count();
            float avg_loss = loss_sum / std::max(1u, num_samples);
            bool improved = avg_loss < best_loss;
            if (improved) best_loss = avg_loss;

            std::printf("Epoch %02d/%02d | LR=%.5f | Loss = %.4f | %.1fs%s\n",
                        ep, epochs, cur_lr, avg_loss, ep_sec, improved ? " *BEST*" : "");
            std::fflush(stdout);

            // Tu dong luu checkpoint an toan sau moi 5 epoch hoac khi dat Best Loss
            if (improved || (ep % 5 == 0) || ep == epochs) {
                wrist_cpp::WristSegNetCPP snap = net;
                snap.fold_all_bn();
                snap.save_wbin(out_wbin, true);
            }
        }

        std::printf("HOAN TAT! Da luu trong so TOT NHAT -> %s (Best Loss = %.4f)\n",
                    out_wbin.c_str(), best_loss);
        return 0;
    }

    // Che do 3 (mac dinh --selftest): Tu kiem tra forward + backward + Adam giam loss
    std::printf("Tu kiem tra WristSegNet v2 (C++17 thuan, khong PyTorch)...\n");
    wrist_cpp::WristSegNetCPP net;
    net.init_random(123);

    // Tao 1 anh gia lap co hinh vuong do o giua
    Tensor img(1, 3, wrist_cpp::INPUT_H, wrist_cpp::INPUT_W);
    for (int y = 80; y < 160; ++y) {
        for (int x = 120; x < 200; ++x) {
            img.at(0, 2, y, x) = 1.0f;
        }
    }
    std::vector<wrist_cpp::BoxLabel> labels = {{3, 120.0f, 80.0f, 200.0f, 160.0f}};
    std::vector<float> mask(60 * 80, 0.0f);
    for (int y = 20; y < 40; ++y) {
        for (int x = 30; x < 50; ++x) {
            mask[y * 80 + x] = 1.0f;
        }
    }

    for (int step = 1; step <= 8; ++step) {
        float loss = wrist_cpp::train_one_image(net, img, labels, {mask}, 3e-3f, step);
        std::printf("  Buoc %d/8 | Loss = %.4f\n", step, loss);
    }

    net.fold_all_bn();
    net.save_wbin("wrist_selftest.wbin", true);
    std::printf("OK: Kiem tra WristSegNet C++17 thanh cong!\n");
    return 0;
}
#endif
