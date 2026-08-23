#include "armor_detector/traditional_detector/light_corner_corrector.hpp"

// C++ standard library
#include <numeric>

namespace rps::auto_aim {

    void LightCornerCorrector::correctCorners(Armor &armor, const cv::Mat &gray_img) {
        // If the width of the light is too small, the correction is not performed
        constexpr int PASS_OPTIMIZE_WIDTH = 3;

        if (armor.left_light.width > PASS_OPTIMIZE_WIDTH) {
            // Find the symmetry axis of the light
            SymmetryAxis left_axis = findSymmetryAxis(gray_img, armor.left_light);
            // Find the corner of the light
            armor.left_light.top = findCorner(gray_img, armor.left_light, left_axis, "top");
            armor.left_light.bottom = findCorner(gray_img, armor.left_light, left_axis, "bottom");
            armor.left_light.center = left_axis.centroid;
        }

        if (armor.right_light.width > PASS_OPTIMIZE_WIDTH) {
            // Find the symmetry axis of the light
            SymmetryAxis right_axis = findSymmetryAxis(gray_img, armor.right_light);
            // Find the corner of the light
            armor.right_light.top = findCorner(gray_img, armor.right_light, right_axis, "top");
            armor.right_light.bottom = findCorner(gray_img, armor.right_light, right_axis, "bottom");
            armor.right_light.center = right_axis.centroid;
        }
    }

    SymmetryAxis LightCornerCorrector::findSymmetryAxis(const cv::Mat &gray_img, const Light &light) {
        constexpr float MAX_BRIGHTNESS = 25;
        constexpr float SCALE = 0.07;

        // Scale the bounding box
        cv::Rect light_box = light.boundingRect();
        light_box.x -= light_box.width * SCALE;
        light_box.y -= light_box.height * SCALE;
        light_box.width += light_box.width * SCALE * 2;
        light_box.height += light_box.height * SCALE * 2;

        // Check boundary
        light_box.x = std::max(light_box.x, 0);
        light_box.x = std::min(light_box.x, gray_img.cols - 1);
        light_box.y = std::max(light_box.y, 0);
        light_box.y = std::min(light_box.y, gray_img.rows - 1);
        light_box.width = std::min(light_box.width, gray_img.cols - light_box.x);
        light_box.height = std::min(light_box.height, gray_img.rows - light_box.y);

        // Get normalized light image
        cv::Mat roi = gray_img(light_box);
        float mean_val = cv::mean(roi)[0];
        roi.convertTo(roi, CV_32F);
        cv::normalize(roi, roi, 0, MAX_BRIGHTNESS, cv::NORM_MINMAX);

        // Calculate the centroid
        cv::Moments moments = cv::moments(roi, false);
        cv::Point2f centroid = cv::Point2f(moments.m10 / moments.m00, moments.m01 / moments.m00) +
                               cv::Point2f(light_box.x, light_box.y);

        // Initialize the PointCloud
        std::vector <cv::Point2f> points;
        for (int i = 0; i < roi.rows; i++) {
            for (int j = 0; j < roi.cols; j++) {
                for (int k = 0; k < std::round(roi.at<float>(i, j)); k++) {
                    points.emplace_back(cv::Point2f(j, i));
                }
            }
        }
        cv::Mat points_mat = cv::Mat(points).reshape(1);

        // PCA (Principal Component Analysis)
        auto pca = cv::PCA(points_mat, cv::Mat(), cv::PCA::DATA_AS_ROW);

        // Get the symmetry axis
        cv::Point2f axis =
                cv::Point2f(pca.eigenvectors.at<float>(0, 0), pca.eigenvectors.at<float>(0, 1));

        // Normalize the axis
        axis = axis / cv::norm(axis);

        return SymmetryAxis{.centroid = centroid, .direction = axis, .mean_val = mean_val};
    }

    cv::Point2f LightCornerCorrector::findCorner(const cv::Mat &gray_img,
                                                 const Light &light,
                                                 const SymmetryAxis &axis,
                                                 std::string order) {
        constexpr float START = 0.8 / 2;
        constexpr float END = 1.2 / 2;

        auto inImage = [&gray_img](const cv::Point &point) -> bool {
            return point.x >= 0 && point.x < gray_img.cols && point.y >= 0 && point.y < gray_img.rows;
        };

        auto distance = [](float x0, float y0, float x1, float y1) -> float {
            return std::sqrt((x0 - x1) * (x0 - x1) + (y0 - y1) * (y0 - y1));
        };

        int oper = order == "top" ? 1 : -1;
        float L = light.length;
        float dx = axis.direction.x * oper;
        float dy = axis.direction.y * oper;

        std::vector <cv::Point2f> candidates;

        // Select multiple corner candidates and take the average as the final corner
        int n = light.width - 2;
        int half_n = std::round(n / 2);
        for (int i = -half_n; i <= half_n; i++) {
            float x0 = axis.centroid.x + L * START * dx + i;
            float y0 = axis.centroid.y + L * START * dy;

            cv::Point2f prev = cv::Point2f(x0, y0);
            cv::Point2f corner = cv::Point2f(x0, y0);
            float max_brightness_diff = 0;
            // Search along the symmetry axis to find the corner that has the maximum brightness difference
            for (float x = x0 + dx, y = y0 + dy; distance(x, y, x0, y0) < L * (END - START);
                 x += dx, y += dy) {
                cv::Point2f cur = cv::Point2f(x, y);
                if (!inImage(cv::Point(cur))) {
                    break;
                }

                float brightness_diff = gray_img.at<uchar>(cv::Point(prev)) - gray_img.at<uchar>(cur);
                if (brightness_diff > max_brightness_diff && gray_img.at<uchar>(prev) > axis.mean_val) {
                    max_brightness_diff = brightness_diff;
                    corner = prev;
                }

                prev = cur;
            }

            candidates.emplace_back(corner);
        }
        cv::Point2f result = std::accumulate(candidates.begin(), candidates.end(), cv::Point2f(0, 0)) /
                             static_cast<float>(candidates.size());

        return result;
    }

    Light LightCornerCorrector::findLightBarycenter(Light light, 
                                                    const cv::Mat &gray_img,
                                                    double extend_dist, 
                                                    double radius_ratio) {
        // std::cout << "LightCornerCorrect!" <<  std::endl;
        // 找到灯条的中心点
        auto center = light.center;
        // std::cout<< "light.rect_center: " << light.center << std::endl;
        // 拟合直线
        cv::Vec4f line;
        cv::fitLine(light.contour, line, cv::DIST_L2, 0, 1e-2, 1e-2);
        
        if(debug_)
        {
        // 获取直线上的两个点用于绘制
        cv::Point pt1, pt2;
        pt1.x = line[2] - 100 * line[0];  // 起始点x坐标
        pt1.y = line[3] - 100 * line[1];  // 起始点y坐标
        pt2.x = line[2] + 100 * line[0];  // 终点x坐标
        pt2.y = line[3] + 100 * line[1];  // 终点y坐标

        // 在图像上绘制直线
        cv::line(gray_img, pt1, pt2, cv::Scalar(0, 255, 0), 2);
        }

        // 计算直线的斜率和截距
        double k = line[1] / line[0];
        if (fabs(line[0]) < 1e-6) { 
            k = 1e6; // 垂直直线标记
        }
        // std::cout<< "k: " << k << std::endl;
        // double b = line[3] - k * line[2];
        // 对中心进行延展
        float first_x, first_y, second_x, second_y;
        float dx = cos(atan(k)) * extend_dist;
        float dy = sin(atan(k)) * extend_dist;
        // std::cout<< "dx: " << dx << " dy: " << dy << std::endl;
        first_x = center.x + dx * ((k > 0) ? 1 : -1);
        first_y = center.y - fabs(dy);
        second_x = center.x + dx * ((k > 0) ? -1 : 1);
        second_y = center.y + fabs(dy);
        // std::cout<< "first_x: " << first_x << " first_y: " << first_y << std::endl;
        // std::cout<< "second_x: " << second_x << " second_y: " << second_y << std::endl;

        // first_x = light.top.x + dx * ((k < 0) ? 1 : -1);
        // first_y = light.top.y - fabs(dy);
        // second_x = light.bottom.x + dx * ((k < 0) ? -1 : 1);
        // second_y = light.bottom.y + fabs(dy);
        cv::Point far_point0 = cv::Point(first_x, first_y); // 延展后最远的点
        cv::Point far_point1 = cv::Point(second_x, second_y); // 延展后最远的点
        // 在图像上绘制两个延展点
        if(debug_) {
            // 绘制far_point0（红色）
            cv::circle(gray_img, center, 3, cv::Scalar(0, 0, 255), -1);

            cv::circle(gray_img, far_point0, 3, cv::Scalar(255, 0, 0), -1);
            
            // 绘制far_point1（蓝色）
            cv::circle(gray_img, far_point1, 3, cv::Scalar(255, 0, 0), -1);
            
            // 可选：添加文本标注
            cv::putText(gray_img, "far_point0", far_point0, 
                        cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 255), 1);
            cv::putText(gray_img, "far_point1", far_point1, 
                        cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 0, 0), 1);
        }
        // 找到轮廓上的两个端点
        // 查找离延展点最近的点
        cv::Point end_point0, end_point1;
        double min_dist0 = 1e5, min_dist1 = 1e5;
        for (auto point: light.contour) {
            double dist0 = cv::norm(far_point0 - point);
            double dist1 = cv::norm(far_point1 - point);
            if (dist0 < min_dist0) {
                min_dist0 = dist0;
                end_point0 = point;
            }
            if (dist1 < min_dist1) {
                min_dist1 = dist1;
                end_point1 = point;
            }
        }
        // 根据端点之间的距离和radius_ratio计算质心检测的半径
        int radius = (int) (radius_ratio * cv::norm(end_point0 - end_point1));
        // 计算两个端点的质心
        cv::Point2f first_barycenter = getBarycenter(gray_img, end_point0, radius);
        cv::Point2f second_barycenter = getBarycenter(gray_img, end_point1, radius);

        if(debug_)
        {
            cv::circle(gray_img,first_barycenter,1,cv::Scalar(0,0,0),-1);
            cv::circle(gray_img,second_barycenter,1,cv::Scalar(0,0,0),-1);

            cv::putText(gray_img, "first_barycenter", far_point0, 
                        cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 255), 1);
            cv::putText(gray_img, "first_barycenter", far_point1, 
                        cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 0, 0), 1);
        }
        // 保证第一个点在上面，第二个点在下面
        if (first_barycenter.y > second_barycenter.y) {
            swap(first_barycenter, second_barycenter);
        }
        // std::cout<<"light.top: "<<light.top<<std::endl;
        // std::cout<<"light.bottom: "<<light.bottom<<std::endl;
        // std::cout<<"first_barycenter: "<<first_barycenter<<std::endl;
        // std::cout<<"second_barycenter: "<<second_barycenter<<std::endl;
        // std::cout<<"-----------------------------------------------"<<std::endl;
        light.top = first_barycenter;
        light.bottom = second_barycenter;
        return light;
    }

// 获得圆形区域重心
    cv::Point2f LightCornerCorrector::getBarycenter(const cv::Mat &gray, const cv::Point center, int radius) {

        // 计算圆形区域的遍历范围

        int x_min = std::max(center.x - radius, 0);
        int x_max = std::min(center.x + radius, gray.cols - 1);
        int y_min = std::max(center.y - radius, 0);
        int y_max = std::min(center.y + radius, gray.rows - 1);

        // 计算圆形区域的灰度和像素坐标
        int gray_sum = 0;
        cv::Point2f pixel_sum = cv::Point2f(0, 0);
        for (int y = y_min; y <= y_max; ++y) {
            for (int x = x_min; x <= x_max; ++x) {
                if ((pow(x - center.x, 2) + pow(y - center.y, 2)) <= pow(radius, 2)) {
                    gray_sum += static_cast<int>(gray.at<uchar>(y, x));
                    pixel_sum += cv::Point2f(x, y) * static_cast<int>(gray.at<uchar>(y, x));
                }
            }
        }
        return pixel_sum / gray_sum;
    }


}
