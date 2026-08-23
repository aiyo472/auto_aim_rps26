#include "armor_detector/neural_net_detector/detector.hpp"

namespace rps::auto_aim
{
#ifdef USE_OPENVINO
    NeuralNetDetector::NeuralNetDetector(const std::string &model_xml_path,
                                         const std::string &model_bin_path,
                                         const double &confidence_threshold, 
                                         const double &nms_threshold,
                                         const ArmorParams &net_armor_params,
                                         const ArmorParams &traditional_armor_params)
        : net_armor_params(net_armor_params),
          traditional_armor_params(traditional_armor_params),
          model_xml_(model_xml_path),
          model_bin_(model_bin_path),
          confidence_threshold_(confidence_threshold),
          nms_threshold_(nms_threshold) {

        if (model_xml_.empty() || model_bin_.empty()) {
            throw std::invalid_argument("OpenVINO model paths cannot be empty!");
        }
        if (model_xml_.substr(model_xml_.find_last_of(".") + 1) != "xml") {
            throw std::invalid_argument("OpenVINO model XML path must end with .xml!");
        }
        if (model_bin_.substr(model_bin_.find_last_of(".") + 1) != "bin") {
            throw std::invalid_argument("OpenVINO model BIN path must end with .bin!");
        }
    }
    
#else  
    NeuralNetDetector::NeuralNetDetector(const std::string &model_path,
                                         const double &confidence_threshold, 
                                         const double &nms_threshold,
                                         const ArmorParams &net_armor_params,
                                         const ArmorParams &traditional_armor_params)
        : net_armor_params(net_armor_params),
          traditional_armor_params(traditional_armor_params),
          model_path_(model_path),
          confidence_threshold_(confidence_threshold),
          nms_threshold_(nms_threshold) {

        if (model_path_.empty()) {
            throw std::invalid_argument("TensorRT model path cannot be empty!");
        }

        if (model_path_.substr(model_path_.find_last_of(".") + 1) != "trt") {
            std::cerr << "Warning: TensorRT model path is not .trt (may cause errors)!" << std::endl;
        }
    }
#endif
// void NeuralNetDetector::init(){
//     std::cout<<"NeuralNetDetector init"<<std::endl;
//     std::cout<<"lizhjfanwoshiniba:"<< model_path_<<std::endl;

//     infer.initmodule(model_path_);
    
// }
bool NeuralNetDetector::init() {
    std::cout << "NeuralNetDetector init..." << std::endl;
    
    if (is_initialized) {
        std::cout << "Warning: Detector already initialized!" << std::endl;
        return true;
    }
    
    // 根据后端执行不同初始化逻辑
#ifdef USE_OPENVINO
    // OpenVINO 初始化
    std::cout << "Loading OpenVINO model:" << std::endl;
    std::cout << "XML: " << model_xml_ << std::endl;
    std::cout << "BIN: " << model_bin_ << std::endl;
    
    // ModelContext ctx;
    
    if (!initialize_model(ctx, model_xml_, model_bin_)) {
        std::cerr << "ERROR: OpenVINO model initialization failed!" << std::endl;
        return false;
    }
    
#else
    // TensorRT 初始化
    std::cout << "Loading TensorRT model: " << model_path_ << std::endl;
    infer.initmodule(model_path_);
    
    // 检查 TensorRT 初始化是否成功（假设 initmodule 返回 bool）
    // 如果 initmodule 不返回状态，需要其他方式检查
    // 这里假设初始化总是成功，实际使用时可能需要修改
#endif
    
    is_initialized = true;
    std::cout << "Detector initialized successfully!" << std::endl;
    return true;
}

std::vector<Armor> NeuralNetDetector::detect(const cv::Mat & input,bool use_tradition_correct_){ 

    // auto start_t = std::chrono::system_clock::now().time_since_epoch();
    #ifdef USE_OPENVINO
    std::vector<detection> result = detect_pose(ctx,input, confidence_threshold_, nms_threshold_);
#else
    std::vector<detection> result = infer.inference(input, confidence_threshold_, nms_threshold_);
#endif
    // std::vector<Infer::detection> result = infer.inference(input, confidence_threshold_, nms_threshold_);
    // auto end_t = std::chrono::system_clock::now().time_since_epoch();
    // std::cout<<1/((end_t-start_t).count()/1000000000.0)<<std::endl;
    armors_.clear();
    this->debug_armors.data.clear();
    for(const auto & detection : result){
        if(detection.keypoints.size() != 4){
            std::cout<<"妈妈生的，一个板竟然没有返回四个点？！"<<std::endl;
            continue;
        }
        //先删除非识别颜色的装甲板，避免后续处理消耗
        ArmorColor color = static_cast<ArmorColor>(detection.classid / TypeGroupSize);
        // if(color != detect_color && color != ArmorColor::WHITE){
        if(color != detect_color){//暂时不识别熄灭装甲板
            continue;
        }
        if(!isFourPointsInImage(input, detection.keypoints)){//检测点是否在图像内
            continue;
        }
        //实现装甲板对象
        /////TODO：通过类的构造函数实现
        Armor armor(detection,color);
        if(use_tradition_correct_)
        {
            tradition_correct(detection,armor,input);
        }
        /////////
        // this->resetArmorFourPoints(input, armor, 0.1);
        if(!isArmorValid(armor,false)) continue;
        
        armors_.push_back(armor);       
        // // std::cout<<"装甲板识别成功"<<std::endl;
    }
    return armors_;
}

void NeuralNetDetector::tradition_correct(const detection &detection, Armor &armor, const cv::Mat &input)
{
    cv::Rect rect;
    cv::Mat new_roi = resize_roi(detection, input,rect);
    a_traditional_detector_->binary_img = a_traditional_detector_->preprocessImage(new_roi);
    traditional_lights_ = a_traditional_detector_->findLights(new_roi, a_traditional_detector_->binary_img);
    if(traditional_lights_.empty()||traditional_lights_.size()<2)   
    {
        // std::cout<<"传统灯条太少："<<traditional_lights_.size()<<std::endl;
        armor.detector_type = DetectorType::NET;
        return;
    }
    std::vector<Light> nearest_lights = find_nearest_lights(traditional_lights_,detection.keypoints,rect);
    //暂时不使用！！！！！！！！！纠正！！！！！！在这里会有奇怪的问题
    if (a_traditional_detector_->corner_corrector != nullptr) 
    {
        // std::cout<<"graysize"<<a_traditional_detector_->gray_img.size()<<std::endl;
        nearest_lights[0] = a_traditional_detector_->corner_corrector->findLightBarycenter(nearest_lights[0], a_traditional_detector_->gray_img);
        nearest_lights[1] = a_traditional_detector_->corner_corrector->findLightBarycenter(nearest_lights[1], a_traditional_detector_->gray_img);
    }
    nearest_lights = transform_light_to_image_coordinate(nearest_lights,rect);
    auto traditional_armor = Armor(nearest_lights[0], nearest_lights[1]);
    // auto type = a_traditional_detector_->isArmor(nearest_lights[0], nearest_lights[1]);
    // if (type != ArmorType::INVALID) {
    // // 不是装甲板不会添加到armors中
    // std::cout<<"type: "<<type<<std::endl;
    // auto traditional_armor = Armor(nearest_lights[0], nearest_lights[1]);
    // traditional_armor.classfication_result = armor.classfication_result;
    // traditional_armor.type = type;
    // armor = traditional_armor;
    // std::cout<<"armor   type"<<armor.type<<std::endl;
    // std::cout<<"传统更新角点"<<std::endl;
    // }
    // else
    // {
    //     std::cout<<"传统认为你不是装甲板,使用网络角点"<<std::endl;
    // }
    if(!isArmorValid(traditional_armor,true))
    {
        // std::cout<<"传统认为你不是装甲板,尝试网络匹配"<<std::endl;
        armor.detector_type = DetectorType::NET;
        return;
    }
    else{
        traditional_armor.type = armor.type;
        traditional_armor.classfication_result = armor.classfication_result;
        armor = traditional_armor;
        armor.detector_type = DetectorType::TRADITION_WITH_NET;
        // std::cout<<"armor   type"<<armor.type<<std::endl;
        // std::cout<<"传统更新角点"<<std::endl;
    }
}

//TODO:根据灯条倾斜角度来调整roi裁剪比例，倾斜角度越大，roi框y方向上缩小越多
cv::Mat NeuralNetDetector::resize_roi(const detection &detection, const cv::Mat &input,cv::Rect &rect)
{
    // 定义x轴扩大比例和y轴缩小比例
    constexpr float x_expand_ratio = 1.3f;  // x方向放大1.2倍
    constexpr float y_shrink_ratio = 0.8f; // y方向缩小到0.65倍
    
    // 计算原始矩形的长宽和中心点坐标
    int original_width = detection.x2 - detection.x1;
    int original_height = detection.y2 - detection.y1;
    int center_roi[2]={(detection.x1 + detection.x2) / 2,(detection.y1 + detection.y2) / 2};
    
    // 计算x轴放大后的宽度和新坐标
    int new_width = static_cast<int>(original_width * x_expand_ratio);
    int new_x1 = center_roi[0] - new_width / 2;
    int new_x2 = center_roi[0] + new_width / 2;
    
    // 计算y轴缩小后的高度和新坐标
    int new_height = static_cast<int>(original_height * y_shrink_ratio);
    int new_y1 = center_roi[1] - new_height / 2;
    int new_y2 = center_roi[1] + new_height / 2;
    
    // 确保坐标不超出图像范围
    new_x1 = std::max(0, new_x1);
    new_x2 = std::min(input.cols - 1, new_x2);
    new_y1 = std::max(0, new_y1);
    new_y2 = std::min(input.rows - 1, new_y2);
    
    // 图像裁剪
    rect = cv::Rect(cv::Point(new_x1, new_y1), cv::Point(new_x2, new_y2));    
    cv::Mat cropped = input(rect).clone();

    // 绘制原始矩形（蓝色）和调整后的矩形（红）
    // cv::rectangle(input, cv::Point(detection.x1, detection.y1), cv::Point(detection.x2, detection.y2), cv::Scalar(0, 0, 255), 2);//原始
    // cv::rectangle(input, cv::Point(new_x1, new_y1),cv::Point(new_x2, new_y2), cv::Scalar(255, 0, 0), 2);//调整
    return cropped;
}

// //找和网络角点最近的一组灯条
// std::array<Light, 2> NeuralNetDetector::find_nearest_lights(std::vector<Light> &lights,std::vector<std::pair<float, float>> keypoints,cv::Rect &rect)
// { 
//     Light closest_left_lightbar;
//     Light closest_right_lightbar;
//     float min_distance_left_light = std::numeric_limits<float>::max();
//     float min_distance_right_light = std::numeric_limits<float>::max();
//     for(auto & light : lights)
//     {
//         // light.top = light.top + cv::Point2f(rect.x, rect.y);
//         // light.bottom = light.bottom + cv::Point2f(rect.x, rect.y);
//         float distance_left_light =
//             cv::norm(cv::Point2f(keypoints[0].first,keypoints[0].second) - light.top - cv::Point2f(rect.x, rect.y)) +
//             cv::norm(cv::Point2f(keypoints[1].first,keypoints[1].second) - light.bottom - cv::Point2f(rect.x, rect.y));
//         if (distance_left_light < min_distance_left_light) 
//         {
//             min_distance_left_light = distance_left_light;
//             closest_left_lightbar = light;
//         }
//         float distance_right_light =
//             cv::norm(cv::Point2f(keypoints[3].first,keypoints[3].second) - light.top - cv::Point2f(rect.x, rect.y)) +
//             cv::norm(cv::Point2f(keypoints[2].first,keypoints[2].second) - light.bottom - cv::Point2f(rect.x, rect.y));   
//         if(distance_right_light < min_distance_right_light)
//         {
//             min_distance_right_light = distance_right_light;
//             closest_right_lightbar = light;
//         }           
//     }
//     return {closest_left_lightbar, closest_right_lightbar};
// }

//找和网络角点最近的一组灯条
std::vector<Light> NeuralNetDetector::find_nearest_lights(std::vector<Light> &lights,std::vector<std::pair<float, float>> keypoints,cv::Rect &rect)
{ 
    Light closest_left_lightbar;
    Light closest_right_lightbar;
    float min_distance_left_light = std::numeric_limits<float>::max();
    float min_distance_right_light = std::numeric_limits<float>::max();
    for(auto & light : lights)
    {
        // light.top = light.top + cv::Point2f(rect.x, rect.y);
        // light.bottom = light.bottom + cv::Point2f(rect.x, rect.y);
        float distance_left_light =
            cv::norm(cv::Point2f(keypoints[0].first,keypoints[0].second) - light.top - cv::Point2f(rect.x, rect.y)) +
            cv::norm(cv::Point2f(keypoints[1].first,keypoints[1].second) - light.bottom - cv::Point2f(rect.x, rect.y));
        if (distance_left_light < min_distance_left_light) 
        {
            min_distance_left_light = distance_left_light;
            closest_left_lightbar = light;
        }
        float distance_right_light =
            cv::norm(cv::Point2f(keypoints[3].first,keypoints[3].second) - light.top - cv::Point2f(rect.x, rect.y)) +
            cv::norm(cv::Point2f(keypoints[2].first,keypoints[2].second) - light.bottom - cv::Point2f(rect.x, rect.y));   
        if(distance_right_light < min_distance_right_light)
        {
            min_distance_right_light = distance_right_light;
            closest_right_lightbar = light;
        }           
    }
    return {closest_left_lightbar, closest_right_lightbar};
}

//把roi坐标系下的灯条转换到图像坐标系
std::vector<Light> NeuralNetDetector::transform_light_to_image_coordinate(std::vector<Light> &lights,cv::Rect &rect)
{
    for(auto & light : lights)
    {
        light.top = light.top + cv::Point2f(rect.x, rect.y);
        light.bottom = light.bottom + cv::Point2f(rect.x, rect.y);
        // light.center = light.center + cv::Point2f(rect.x, rect.y);
        light = Light(light.top, light.bottom);
    }
    return lights;
}
//判断装甲板是否合格,传统和网络判断的参数不同，通过is_tradition切换
bool NeuralNetDetector::isArmorValid(const Armor &armor,bool is_tradition){
    //正常情况下，这个if是无意义的依托屎，so如果看到这条输出，那代码可能有点完蛋了
    if (!armor.left_light.top.x || !armor.left_light.top.y || 
        !armor.left_light.bottom.x || !armor.left_light.bottom.y ||
        !armor.right_light.top.x || !armor.right_light.top.y || 
        !armor.right_light.bottom.x || !armor.right_light.bottom.y) {
            std::cout<<"灯条无效"<<std::endl;
        return false;
    }

    ArmorParams armor_params = is_tradition ? traditional_armor_params : net_armor_params;
    // // std::cout<<"armor_params.net_min_width_length_radio: "<<armor_params.min_width_length_radio<<std::endl;
    
    //1. 灯条长度比例
    float light_length_ratio = armor.left_light.length < armor.right_light.length ? armor.left_light.length / armor.right_light.length 
                                                                                    : armor.right_light.length / armor.left_light.length;
    bool is_length_ratio_ok = light_length_ratio > armor_params.min_light_ratio;
    // std::cout<<"is_length_ratio_ok: "<<is_length_ratio_ok<<std::endl;
    //2. 装甲板宽长比小于一定阈值  //   灯条中心间距离（单位：灯条长度）
    float avg_length = (armor.left_light.length + armor.right_light.length) / 2;
    // std::cout<<"avg_length: "<<avg_length<<std::endl;
    float width_length_radio = cv::norm(armor.left_light.center - armor.right_light.center) / avg_length;
    // std::cout<<"cv::norm(armor.left_light.center - armor.right_light.center): "<<cv::norm(armor.left_light.center - armor.right_light.center)<<std::endl;
    bool width_length_radio_ok = width_length_radio > armor_params.min_width_length_radio;
    // std::cout<<"width_length_radio: "<<width_length_radio<<std::endl;
    // std::cout<<"width_length_radio_ok: "<<width_length_radio_ok<<std::endl;
    // std::cout<<"-------------------------------------"<<std::endl;    
    //3. 灯条中心连线与水平线的夹角
    cv::Point2f diff = armor.left_light.center - armor.right_light.center;
    float angle = std::abs(std::atan(diff.y / diff.x)) / CV_PI * 180;
    bool angle_ok = angle < armor_params.max_angle;
    // std::cout<<"angle_ok: "<<angle_ok<<std::endl;
    // 4.两个灯条的角度差绝对值
    double angle_diff = std::abs(armor.left_light.tilt_angle - armor.right_light.tilt_angle);
    // std::cout<<"angle_diff:"<<angle_diff<<std::endl;
    // std::cout<<"armor_params.max_angle_diff: "<<armor_params.max_angle_diff<<std::endl;
    // std::cout<<"-----------------------------------------------"<<std::endl;
    bool angle_diff_ok = angle_diff < armor_params.max_angle_diff;
    bool is_armor_valid = is_length_ratio_ok 
        && angle_ok
        && width_length_radio_ok 
        && angle_diff_ok;
    
    //debug message
    armor_data.center_x = (armor.left_light.center.x + armor.right_light.center.x) / 2;
    armor_data.light_ratio = light_length_ratio;
    armor_data.light_ratio_ok = is_length_ratio_ok;
    armor_data.width_length_radio = width_length_radio;
    armor_data.width_length_radio_ok = width_length_radio_ok;   
    armor_data.angle = angle;
    armor_data.angle_ok = angle_ok;
    armor_data.light_angle_1 = armor.left_light.tilt_angle;
    armor_data.light_angle_2 = armor.right_light.tilt_angle;
    armor_data.angle_diff = angle_diff;
    armor_data.angle_diff_ok = angle_diff_ok;
    // armor_data.is_armor = isArmorValid(armor);
    armor_data.is_armor = is_armor_valid;
    this->debug_armors.data.emplace_back(armor_data);     
    return is_armor_valid;
}
void NeuralNetDetector::resetArmorFourPoints(const cv::Mat& src, Armor& armor, double radius) {
    // double dist = 0.5 * cv::norm(armor.left_light.top - armor.right_light.top) +
    //               0.5 * cv::norm(armor.left_light.bottom - armor.right_light.bottom);
    double dist = 0.5 * cv::norm(armor.left_light.top - armor.left_light.bottom) +
                0.5 * cv::norm(armor.right_light.top - armor.right_light.bottom);
    int r = radius * dist;
    std::vector<cv::Point2f> four_points{armor.left_light.bottom, 
                                        armor.left_light.top, 
                                        armor.right_light.top, 
                                        armor.right_light.bottom};
    std::vector<cv::Point2f> reset_points;
    for(auto point : four_points) {
        
        cv::Point center = point;
        int x_min = std::max(center.x - r, 0);
        int x_max = std::min(center.x + r, src.cols - 1);
        int y_min = std::max(center.y - r, 0);
        int y_max = std::min(center.y + r, src.rows - 1);

        int gray_sum = 0;
        cv::Point2f pixel_sum = cv::Point2f(0, 0);
        for (int y = y_min; y <= y_max; ++y) {
            for (int x = x_min; x <= x_max; ++x) {
                if (cv::norm(cv::Point(x, y) - center) > r) continue;
                int gray_num = 0;
                switch(armor.color) {
                    case BLUE:
                        gray_num = src.at<cv::Vec3b>(y, x)[0];
                        break;
                    case RED:
                        gray_num = src.at<cv::Vec3b>(y, x)[2];
                        break;
                    case WHITE:
                        return;
                }
                pixel_sum += cv::Point2f(x, y) * gray_num;
                gray_sum += gray_num;
            }
        }
        reset_points.push_back(pixel_sum / gray_sum);//逻辑上类似灰度重心法
    }
    armor.left_light.bottom = reset_points[0];
    armor.left_light.top = reset_points[1];
    armor.right_light.top = reset_points[2];
    armor.right_light.bottom = reset_points[3];
}

bool NeuralNetDetector::isFourPointsInImage(const cv::Mat& src, const std::vector<std::pair<float, float>>& points){
    for (const auto & point : points) {
        if (point.first < 0 || point.first >= src.cols || point.second < 0 || point.second >= src.rows) {
            // std::cout << "Point out of image, delete armor!" << std::endl;
            return false; // 有点不在图像内
        }
    }
    return true; // 所有点都在图像内
}
void NeuralNetDetector::drawResults(cv::Mat &img){
    // Draw armors
    // std::cout << "armors_: " << armors_.size() << std::endl;
    for (const auto & armor : armors_) {
        cv::line(img, armor.left_light.top, armor.right_light.top, cv::Scalar(0, 255, 0), 1);
        cv::line(img, armor.left_light.bottom, armor.right_light.bottom, cv::Scalar(0, 255, 0), 1);
        auto line_color = armor.color == ArmorColor::RED ?  cv::Scalar(255, 0, 0):cv::Scalar(0, 0, 255);
        cv::line(img,armor.left_light.top, armor.left_light.bottom, line_color, 1);
        cv::line(img,armor.right_light.top, armor.right_light.bottom, line_color, 1);
        cv::circle(img, armor.left_light.top, 3, cv::Scalar(255, 255, 255), 1);
        cv::circle(img, armor.left_light.bottom, 3, cv::Scalar(255, 255, 255), 1);
        cv::circle(img, armor.right_light.top, 3, cv::Scalar(255, 255, 255), 1);
        cv::circle(img, armor.right_light.bottom, 3, cv::Scalar(255, 255, 255), 1);
    }

    // Show numbers and confidence
    for (const auto & armor : armors_) {
        std::string detector_type = detectorTypeToString(armor.detector_type);
        cv::putText(
        img, armor.classfication_result + ' ' + detector_type, cv::Point(armor.left_light.top.x, armor.left_light.top.y - 10), cv::FONT_HERSHEY_SIMPLEX, 0.4,
        cv::Scalar(0, 255, 255), 1);
    }
    // cv::putText(img,)
}
std::string NeuralNetDetector::detectorTypeToString(DetectorType type) 
    {
        switch (type) {
            case DetectorType::TRADITION:               return "TRADITION";
            case DetectorType::TRADITION_WITH_NET:      return "TRADITION_WITH_NET";
            case DetectorType::NET:                     return "NET";
            default:                                    
                // std::cout<<"Unknown detector type"<<type<<std::endl;
                return "UNKNOWN";
        }
    }

} // namespace rps::auto_aim
