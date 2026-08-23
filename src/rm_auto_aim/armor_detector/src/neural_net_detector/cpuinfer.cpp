// Copyright (c) 2026 RPSvision WangXi
#include "armor_detector/neural_net_detector/cpuinfer.h"

cv::Mat preprocess_image(const cv::Mat& source, int input_h, int input_w, 
                        float& ratio, int& border_w, int& border_h) {
    int h = source.rows;
    int w = source.cols;
    ratio = std::min(static_cast<float>(input_h) / h, static_cast<float>(input_w) / w);
    int nh = static_cast<int>(h * ratio);
    int nw = static_cast<int>(w * ratio);
    border_w = (input_w - nw) / 2;
    border_h = (input_h - nh) / 2;
    int top = border_h;
    int bottom = input_h - nh - top;
    int left = border_w;
    int right = input_w - nw - left;
    cv::Mat resized, filled;
    cv::resize(source, resized, cv::Size(nw, nh), cv::INTER_LINEAR);
    cv::copyMakeBorder(resized, filled, top, bottom, left, right, 
                      cv::BORDER_CONSTANT, cv::Scalar(127, 127, 127));
    return filled;
}

bool initialize_model(ModelContext& ctx, 
                     const std::string& xml_path, 
                     const std::string& bin_path,
                     const std::string& device_name) {
    try {
        ctx.model = ctx.core.read_model(xml_path, bin_path);
        ctx.ppp = new ov::preprocess::PrePostProcessor(ctx.model);
        ctx.ppp->input().tensor().set_element_type(ov::element::u8).set_layout("NHWC").set_color_format(ov::preprocess::ColorFormat::BGR);
        ctx.ppp->input().preprocess().convert_element_type(ov::element::f32).convert_color(ov::preprocess::ColorFormat::RGB).scale({255., 255., 255.}).convert_layout("NCHW");
        ctx.ppp->output().tensor().set_element_type(ov::element::f32);
        ctx.model = ctx.ppp->build();
        ctx.compiled_model = ctx.core.compile_model(ctx.model, device_name);
        auto input_port = ctx.compiled_model.input();
        ctx.input_shape = input_port.get_shape();
        ctx.input_h = ctx.input_shape[1];
        ctx.input_w = ctx.input_shape[2];
        ctx.initialized = true;
        auto input_type = input_port.get_element_type();
        std::cout << "输入精度: " << input_type << std::endl;
        return true;
    } catch (const std::exception& e) {
        std::cerr << "模型初始化失败: " << e.what() << std::endl;
        return false;
    }
}

std::vector<detection> detect_pose(ModelContext& ctx, 
                                  const cv::Mat& image,
                                  float score_threshold,
                                  float nms_threshold) {
    std::vector<detection> results;
    
    if (!ctx.initialized) {
        std::cerr << "错误: 模型未初始化，请先调用initialize_model()" << std::endl;
        return results;
    }

    float ratio;
    int border_w, border_h;
    
    cv::Mat filled_img = preprocess_image(image, ctx.input_h, ctx.input_w, ratio, border_w, border_h);

    uchar* input_data = (uchar*)filled_img.data;
    ov::Tensor input_tensor(ctx.compiled_model.input().get_element_type(), 
                          ctx.input_shape, input_data);
    ov::InferRequest infer_request = ctx.compiled_model.create_infer_request();
    infer_request.set_input_tensor(input_tensor);
    infer_request.infer();

    auto output_tensor = infer_request.get_output_tensor(0);
    auto output_shape = output_tensor.get_shape();
    float* data = output_tensor.data<float>();
    cv::Mat output_buffer(output_shape[1], output_shape[2], CV_32F, data);

    std::vector<int> class_ids;
    std::vector<float> class_scores;
    std::vector<cv::Rect> boxes;
    std::vector<std::vector<std::pair<float, float>>> objects_keypoints;
    
    int s1 = 4 + NUM_CLASSES;
    for (int i = 0; i < output_buffer.rows; ++i) {
        float* row_ptr = output_buffer.ptr<float>(i); 
    
        float max_score = 0.0f;
        int max_idx = -1;
        for (int c = 4; c < s1; ++c) { 
            if (row_ptr[c] > max_score) {
                max_score = row_ptr[c];
                max_idx = c - 4; 
            }
        }
        if (max_score <= score_threshold) continue; 
    
        float cx = row_ptr[0], cy = row_ptr[1];
        float w = row_ptr[2], h = row_ptr[3];

        int x1 = static_cast<int>((cx - 0.5f * w - border_w) / ratio);
        int y1 = static_cast<int>((cy - 0.5f * h - border_h) / ratio);
        int x2 = static_cast<int>((cx + 0.5f * w - border_w) / ratio);
        int y2 = static_cast<int>((cy + 0.5f * h - border_h) / ratio);
    
        std::vector<std::pair<float, float>> keypoints;
        keypoints.reserve(NUM_POINT); 
        for (int k = 0; k < NUM_POINT; ++k) {
            float kx = (row_ptr[s1 + k * 2] - border_w) / ratio;
            float ky = (row_ptr[s1 + 1 + k * 2] - border_h) / ratio;
            keypoints.emplace_back(kx, ky);
        }
    
        class_ids.push_back(max_idx);
        class_scores.push_back(max_score);
        boxes.emplace_back(x1, y1, x2 - x1, y2 - y1); 
        objects_keypoints.push_back(keypoints);
    }
    
    std::vector<int> indices;
    cv::dnn::NMSBoxes(boxes, class_scores, score_threshold, nms_threshold, indices);
    
    results.reserve(indices.size());
    for (int idx : indices) {
        const auto& box = boxes[idx];
        results.push_back({
            class_ids[idx],
            class_scores[idx],
            box.x,
            box.y,
            box.x + box.width,
            box.y + box.height,
            objects_keypoints[idx]
        });
    }
    return results;
}

void visualize_results(cv::Mat& image, const std::vector<detection>& detections) {
    for (const auto& det : detections) {
        cv::rectangle(image, cv::Rect(cvRound(det.x1), cvRound(det.y1),
                                     cvRound(det.x2 - det.x1), cvRound(det.y2 - det.y1)),
                                     cv::Scalar(0, 255, 0), 2);
        
        std::string label = cv::format("%.2f", det.confidence);
        cv::putText(image, label, cv::Point(det.x1 + 2, det.y1 - 5),
                   cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 1);
        
        std::vector<cv::Point> pts;
        for (size_t t = 0; t < det.keypoints.size(); t++) {
            float x = det.keypoints[t].first;
            float y = det.keypoints[t].second;
            pts.push_back(cv::Point(static_cast<int>(std::round(x)), static_cast<int>(std::round(y))));
        }
        cv::polylines(image, pts, true, cv::Scalar(0, 255, 0), 1, cv::LINE_AA, 0);
    }
}
