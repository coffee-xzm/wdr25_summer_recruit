# github项目代码报告  
本项目选用的是陈君的rm_vision开源代码：https://github.com/chenjunnn/rm_vision  
## .代码模块划分和调用关系的UML图
![UML图](./image/UML图.png)
## .关键算法原理讲解
 
### 一.项目代码中识别寻找灯条，并判断灯条颜色的算法 
#### 1.查找灯条先经典步骤换成灰度图，阈值化处理，然后找轮廓，遍历轮廓，排除点数太少的噪点轮廓  
```C
detector::preprocessImage(const cv::Mat & rgb_img)
{
  // 将RGB图像转换为灰度图像
  cv::Mat gray_img;
  cv::cvtColor(rgb_img, gray_img, cv::COLOR_RGB2GRAY);

  // 对灰度图像进行二值化处理
  cv::Mat binary_img;
  // 使用指定的阈值(binary_thres)将灰度图转换为二值图，超过阈值的像素设为255(白色)，否则为0(黑色)
  cv::threshold(gray_img, binary_img, binary_thres, 255, cv::THRESH_BINARY);

  return binary_img;
}
std::vector<Light> Detector::findLights(const cv::Mat & rgb_img, const cv::Mat & binary_img)
{
  using std::vector;
  
  // 存储轮廓点集和轮廓层级关系
  vector<vector<cv::Point>> contours;
  vector<cv::Vec4i> hierarchy;
  
  // 从二值化图像中查找轮廓
  // RETR_EXTERNAL: 只检测最外层轮廓
  // CHAIN_APPROX_SIMPLE: 仅保留轮廓的端点，压缩轮廓点
  cv::findContours(binary_img, contours, hierarchy, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

  // 存储检测到的灯光目标
  vector<Light> lights;
  // 清空调试用的灯光数据存储
  this->debug_lights.data.clear();

  // 遍历每个找到的轮廓
  for (const auto & contour : contours) {
    // 过滤掉点数过少的轮廓(可能是噪声)
    if (contour.size() < 5) continue;

    // 计算轮廓的最小外接矩形(可以是旋转的矩形)
    auto r_rect = cv::minAreaRect(contour);
    // 根据最小外接矩形创建灯光目标对象并添加到列表
    auto light = Light(r_rect);
  }
  
}
```
#### 2.先获得轮廓的可旋转外接矩形，然后用改矩形初始化一个Light对象，方便调用isLight函数判断各种特征是否为灯条（通过判断长宽比和倾斜角度的范围）  
```C
bool Detector::isLight(const Light & light)
{
  // 计算灯光目标的宽长比(短边/长边)
  float ratio = light.width / light.length;
  // 判断宽长比是否在预设的有效范围内
  bool ratio_ok = l.min_ratio < ratio && ratio < l.max_ratio;

  // 判断灯光目标的倾斜角度是否小于最大允许角度
  bool angle_ok = light.tilt_angle < l.max_angle;

  // 综合宽长比和角度判断是否为有效灯光
  bool is_light = ratio_ok && angle_ok;

  // 填充调试信息
  auto_aim_interfaces::msg::DebugLight light_data;
  light_data.center_x = light.center.x;  // 记录灯光中心x坐标
  light_data.ratio = ratio;              // 记录宽长比
  light_data.angle = light.tilt_angle;   // 记录倾斜角度
  light_data.is_light = is_light;        // 记录判断结果
  this->debug_lights.data.emplace_back(light_data);  // 添加到调试数据列表

  return is_light;
}
```
#### 3.如果是，则对灯条求轴对齐的最小外接矩形，判断确保矩形完全在图像范围内，避免后续访问越界。确保矩形不越界的代码思路是矩形的宽高大于0，矩形的x，y的坐标大于0，同时矩形的x，y坐标加上矩形的宽或高，不超过整个图像的宽度和高度
```C
 if (isLight(light)) {
      auto rect = light.boundingRect();
      if (  // Avoid assertion failed
        0 <= rect.x && 0 <= rect.width && rect.x + rect.width <= rbg_img.cols && 0 <= rect.y &&
        0 <= rect.height && rect.y + rect.height <= rbg_img.rows) 
```
#### 4.然后再用rbg_img函数将矩形区域换成Mat类型的ROI，再遍历ROI中的每一个像素（双重for循环），排除掉不在轮廓里的像素点（用opencv的pointPolygonTest函数），然后对轮廓里的每一个点找到红色通道和蓝色通道累加（用roi.at<cv::Vec3b>(i, j)[0] 中at这个成员函数）
```C
// 初始化红色和蓝色通道的像素值总和
int sum_r = 0, sum_b = 0;
// 从原始图像中提取感兴趣区域(ROI)
auto roi = rgb_img(rect);

// 遍历ROI区域的每个像素
for (int i = 0; i < roi.rows; i++) {
  for (int j = 0; j < roi.cols; j++) {
    // 判断当前像素是否在轮廓内部
    // (将ROI坐标转换为原图坐标进行测试)
    if (cv::pointPolygonTest(contour, cv::Point2f(j + rect.x, i + rect.y), false) >= 0) {
      // 若在轮廓内，累加红色通道(索引0)和蓝色通道(索引2)的像素值
      sum_r += roi.at<cv::Vec3b>(i, j)[0];
      sum_b += roi.at<cv::Vec3b>(i, j)[2];
    }
  }
}

// 根据红蓝光像素值总和判断灯光颜色
// 红色总和大于蓝色则为红色，否则为蓝色
light.color = sum_r > sum_b ? RED : BLUE;
// 将判断好颜色的灯光对象添加到结果列表
lights.emplace_back(light);
```
#### 5.最后只需判断比较蓝色和红色哪个像素和的大小，从而可以判断该Light对象的颜色 
   
### 二.项目代码中正确配对灯条对，并区分识别大小装甲板
#### 1.传入获得的灯条集合lights，依次遍历所有两个灯条（两个for循环），同时判断该两个灯条的颜色是否为要检测的颜色（一个if（）continue；），不是直接跳，是的话再进行接下来的判断函数
```C
std::vector<Armor> Detector::matchLights(const std::vector<Light> & lights)
{
  std::vector<Armor> armors;
  this->debug_armors.data.clear();

  // 遍历所有的灯条对
  for (auto light_1 = lights.begin(); light_1 != lights.end(); light_1++) {
    for (auto light_2 = light_1 + 1; light_2 != lights.end(); light_2++) {
      if (light_1->color != detect_color || light_2->color != detect_color) continue;

      if (containLight(*light_1, *light_2, lights)) {
        continue;
      }

```
#### 2.判断这两个灯条之间是否包含别的灯条（判断该两个灯条是否为正确的一对灯条），对该函数传入要检测的两个灯条，以及所有灯条的集合，然后获得由这两个灯条上下四个顶点连成围成的矩形，再依次遍历灯条集合的剩下的灯条，（通过opencv中的contains函数，来判断遍历的灯条的顶点底点中点是否在围成的矩形中），如果这些点被包含在矩形区域中就返回true，表示该两个灯条含别的灯条，在原函数中跳过这两个灯条，反之则表示这两个灯条之间不含别的灯条，继续进行接下来的处理判断
```C
bool Detector::containLight(
  const Light & light_1, const Light & light_2, const std::vector<Light> & lights)
{
  // 获取两个灯光的四个顶点(顶部和底部)
  auto points = std::vector<cv::Point2f>{light_1.top, light_1.bottom, light_2.top, light_2.bottom};
  // 计算这四个点组成的边界矩形
  auto bounding_rect = cv::boundingRect(points);

  // 检查其他灯光是否在该边界矩形内
  for (const auto & test_light : lights) {
    // 跳过当前两个灯光本身
    if (test_light.center == light_1.center || test_light.center == light_2.center) continue;

    // 若测试灯光的顶点或中心在边界矩形内，返回true
    if (
      bounding_rect.contains(test_light.top) || bounding_rect.contains(test_light.bottom) ||
      bounding_rect.contains(test_light.center)) {
      return true;
    }
  }

  // 未发现其他灯光在区域内，返回false
  return false;
}
```
#### 3.再判断这两个灯条之间的装甲板是大装甲板还是小装甲板。通过长宽比的比较，若长宽比的范围在给定的范围内，light_ratio_ok为true；装甲板的两个灯条中心距离与灯条长度的比例是固定的（小型和大型装甲板有不同的比例范围），通过过范围判断是大装甲板还是小装甲板，如果都不是就返回false；装甲板的匹配的两个灯条接近水平排列，通过diff.y / diff.x计算斜率，再用atan得到弧度，转换为角度（0~90 度），再判断转换的角度是否在范围内，在范围内就为true；最后三个都为true就得到该两个灯条之间的为装甲板，再通过第二个条件来进一步判断是大装甲板还是小装甲板，回到父级原函数，就可得到两个灯条之间为什么装甲板
```C
ArmorType Detector::isArmor(const Light & light_1, const Light & light_2)
{
  // 计算两个灯光长度的比值(短边/长边)
  float light_length_ratio = light_1.length < light_2.length ? light_1.length / light_2.length
                                                             : light_2.length / light_1.length;
  // 检查灯光长度比例是否符合要求
  bool light_ratio_ok = light_length_ratio > a.min_light_ratio;

  // 计算两个灯光中心距离与平均长度的比值(归一化处理)
  float avg_light_length = (light_1.length + light_2.length) / 2;
  float center_distance = cv::norm(light_1.center - light_2.center) / avg_light_length;
  // 检查中心距离是否在有效范围内(区分大小装甲板)
  bool center_distance_ok = (a.min_small_center_distance <= center_distance &&
                             center_distance < a.max_small_center_distance) ||
                            (a.min_large_center_distance <= center_distance &&
                             center_distance < a.max_large_center_distance);

  // 计算两灯光中心连线与水平线的夹角
  cv::Point2f diff = light_1.center - light_2.center;
  float angle = std::abs(std::atan(diff.y / diff.x)) / CV_PI * 180;
  // 检查夹角是否在允许范围内
  bool angle_ok = angle < a.max_angle;

  // 综合判断是否构成有效装甲板
  bool is_armor = light_ratio_ok && center_distance_ok && angle_ok;

  // 判断装甲板类型
  ArmorType type;
  if (is_armor) {
    // 根据中心距离判断是大型还是小型装甲板
    type = center_distance > a.min_large_center_distance ? ArmorType::LARGE : ArmorType::SMALL;
  } else {
    type = ArmorType::INVALID;  // 无效装甲板
  }

  // 填充调试信息
  auto_aim_interfaces::msg::DebugArmor armor_data;
  armor_data.type = ARMOR_TYPE_STR[static_cast<int>(type)];
  armor_data.center_x = (light_1.center.x + light_2.center.x) / 2;  // 装甲板中心x坐标
  armor_data.light_ratio = light_length_ratio;                      // 灯光长度比
  armor_data.center_distance = center_distance;                      // 归一化中心距离
  armor_data.angle = angle;                                          // 中心连线夹角
  this->debug_armors.data.emplace_back(armor_data);                  // 添加到调试数据列表

  return type;
}
```
#### 4.最后依旧利用emplace_back()不断将识别判断出来的armor更新进入armors中
  
### 三.通过扩展卡尔曼滤波器（EKF）实现预测 
#### 1.先在头文件定义了各种变量 
```C
explicit ExtendedKalmanFilter(
const VecVecFunc & f, //f：状态转移函数（非线性）
const VecVecFunc h,//h：观测函数（非线性）
const VecMatFunc & j_f,//j_f：状态转移函数的雅克比矩阵
const VecMatFunc & j_h,//j_h：观测函数的雅克比矩阵
const VoidMatFunc & u_q,//u_q：过程噪声协方差矩阵更新函数
const VecMatFunc & u_r,//u_r：测量噪声协方差矩阵更新函数
const Eigen::MatrixXd & P0//P0：初始协方差矩阵
);
```
#### 2.初始化，设置初始状态和协方差矩阵
用于设置滤波器的初始状态，将后验状态x_post设置为初始状态向量x0
```C
void ExtendedKalmanFilter::setState(const Eigen::VectorXd & x0) { x_post = x0; }
```
#### 3.预测，基于系统模型预测下一状态
##### 1 计算当前状态的雅克比矩阵F和过程噪声协方差Q
##### 2 使用状态转移函数f预测先验状态x_pri
##### 3 更新先验协方差矩阵P_pri，公式为：P_pri = F * P_post * F^T + Q
##### 4 为了处理没有新测量值的情况，将先验值赋给后验值
##### 5 返回预测的先验状态
```C
Eigen::MatrixXd ExtendedKalmanFilter::predict()
{
  F = jacobian_f(x_post), Q = update_Q();

  x_pri = f(x_post);
  P_pri = F * P_post * F.transpose() + Q;
  //.transpose()是 Eigen 矩阵类的成员函数，用于计算矩阵的转置。

  // 处理在下一次预测前没有测量值的情况
  x_post = x_pri;
  P_post = P_pri;

  return x_pri;
}
```
#### 4.更新：利用新的测量值修正预测结果，得到更准确的状态估计
##### 1 计算观测模型的雅克比矩阵H和测量噪声协方差R
##### 2 计算卡尔曼增益K，公式为：K = P_pri * H^T * (H * P_pri * H^T + R)⁻¹
##### 3 使用测量残差更新状态估计：x_post = x_pri + K * (z - h(x_pri))，其中z - h(x_pri)是测量残差
##### 4 更新后验协方差矩阵：P_post = (I - K * H) * P_pri
##### 5 返回更新后的后验状态
```C
Eigen::MatrixXd ExtendedKalmanFilter::update(const Eigen::VectorXd & z)
{
  H = jacobian_h(x_pri), R = update_R(z);
//jacobian_h()是在构造 ExtendedKalmanFilter 时传入的函数对象（VecMatFunc 类型），用于计算观测模型 h(x) 的雅克比矩阵
//update_R()是传入的测量噪声协方差更新函数（VecMatFunc 类型），用于根据测量值 z 动态调整测量噪声协方差矩阵 R。
  K = P_pri * H.transpose() * (H * P_pri * H.transpose() + R).inverse();
//.inverse()是 Eigen 矩阵类的成员函数，用于计算矩阵的逆矩阵（要求矩阵可逆）。
  x_post = x_pri + K * (z - h(x_pri));
  P_post = (I - K * H) * P_pri;

  return x_post;
}
```
### 四.利用EKF预测结果，来管理和更新跟踪状态，处理装甲板识别跳变问题
#### 更新跟踪状态
```C
void Tracker::update(const Armors::SharedPtr & armors_msg)
{
    // 步骤1：EKF预测（基于上一时刻状态和运动模型推测当前状态）
    Eigen::VectorXd ekf_prediction = ekf.predict();
    // 先用预测结果作为当前目标状态的初始值
    target_state = ekf_prediction;

    bool matched = false;  // 标记是否成功匹配到目标装甲板
    // 仅当检测到装甲板时才进行匹配和更新
    if (!armors_msg->armors.empty()) {
        // 用于存储同ID的最佳匹配装甲板
        Armor same_id_armor;
        // 统计同ID装甲板的数量
        int same_id_armors_count = 0;
        // 从EKF预测状态反推装甲板的理论位置
        auto predicted_position = getArmorPositionFromState(ekf_prediction);
        // 记录最小位置偏差（用于寻找最佳匹配）
        double min_position_diff = DBL_MAX;
        // 记录最小偏航角偏差
        double yaw_diff = DBL_MAX;

        // 遍历所有检测到的装甲板，寻找同ID的最佳匹配
        for (const auto & armor : armors_msg->armors) {
            // 只处理与当前跟踪ID相同的装甲板
            if (armor.number == tracked_id) {
                same_id_armors_count++;  // 同ID计数+1
                
                // 将装甲板位置转换为Eigen向量
                Eigen::Vector3d position_vec(
                    armor.pose.position.x, 
                    armor.pose.position.y, 
                    armor.pose.position.z
                );
                // 计算预测位置与实际检测位置的欧式距离
                double position_diff = (predicted_position - position_vec).norm();

                // 找到距离预测位置最近的装甲板
                if (position_diff < min_position_diff) {
                    min_position_diff = position_diff;  // 更新最小位置差
                    // 计算偏航角偏差（实际与预测的角度差）
                    yaw_diff = abs(orientationToYaw(armor.pose.orientation) - ekf_prediction(6));
                    tracked_armor = armor;  // 更新当前跟踪的装甲板
                }
            }
        }

        // 步骤3：判断是否匹配成功（位置和角度偏差均在阈值范围内）
        if (min_position_diff < max_match_distance_ && yaw_diff < max_match_yaw_diff_) {
            matched = true;  // 标记匹配成功
            
            // 构造测量向量（包含装甲板的x,y,z坐标和偏航角）
            double measured_yaw = orientationToYaw(tracked_armor.pose.orientation);
            measurement = Eigen::Vector4d(
                tracked_armor.pose.position.x,
                tracked_armor.pose.position.y,
                tracked_armor.pose.position.z,
                measured_yaw
            );
            
            // 使用测量值更新EKF，修正预测结果得到更准确的状态
            target_state = ekf.update(measurement);
        }
        // 步骤4：处理同ID但偏航角突变的情况（可能是目标旋转导致装甲板切换）
        else if (same_id_armors_count == 1 && yaw_diff > max_match_yaw_diff_) {
            handleArmorJump(same_id_armor);
        }
    }

    // 步骤5：限制半径参数范围（防止EKF估计异常，保证物理合理性）
    // 半径过小（小于0.12）时强制修正
    if (target_state(8) < 0.12) {
        target_state(8) = 0.12;
        ekf.setState(target_state);  // 同步更新EKF状态
    }
    // 半径过大（大于0.4）时强制修正
    else if (target_state(8) > 0.4) {
        target_state(8) = 0.4;
        ekf.setState(target_state);  // 同步更新EKF状态
    }

    // 步骤6：更新跟踪状态机（根据匹配结果切换状态）
    if (tracker_state == DETECTING) {  // 当前处于检测状态
        if (matched) {  // 成功匹配
            detect_count_++;  // 连续匹配计数+1
            // 连续匹配次数超过阈值，进入稳定跟踪状态
            if (detect_count_ > tracking_thres) {
                tracker_state = TRACKING;
            }
        } else {  // 未匹配
            detect_count_ = 0;  // 重置连续匹配计数
            tracker_state = LOST;  // 切换到丢失状态
        }
    }
    // 其他状态（TRACKING/TEMP_LOST等）的切换逻辑类似（此处省略）
}
```
1 EKF 预测：调用ekf.predict()得到先验状态，作为当前状态的初始估计  
2 同 ID 匹配：仅匹配与tracked_id相同的装甲板（排除其他目标），并计算与预测位置的差异，选择最接近的装甲板  
3 匹配判断：若位置差和偏航角差在阈值内，认为匹配成功，调用ekf.update()用观测值修正状态  
4 跳变处理：当同数字ID装甲板的偏航角突变时（如目标旋转导致检测到相邻装甲板），调用handleArmorJump调整状态
5 状态限制：强制将半径r限制在 0.12~0.4m（物理合理范围），避免 EKF 发散  
6 状态机：通过detect_count_和lost_count_管理状态切换，确保跟踪稳定性    
#### 处理装甲板跳变（handleArmorJump 方法）
```C
void Tracker::handleArmorJump(const Armor & current_armor)
{
    // 将装甲板姿态的四元数转换为偏航角（绕z轴旋转角度）
    double yaw = orientationToYaw(current_armor.pose.orientation);
    // 更新目标状态中的偏航角（状态向量第6个元素存储偏航角）
    target_state(6) = yaw;
    // 更新跟踪的装甲板数量类型
    updateArmorsNum(current_armor);

    // 处理具有4个装甲板的普通机器人（前后各2个装甲板，存在半径和高度差异）
    if (tracked_armors_num == ArmorsNum::NORMAL_4) {
        // 计算当前装甲板与上一状态的高度差
        dz = target_state(4) - current_armor.pose.position.z;
        // 更新目标状态中的高度（状态向量第4个元素存储高度）
        target_state(4) = current_armor.pose.position.z;
        // 交换两个半径参数（前后装甲板距离机器人中心的半径可能不同）
        // target_state(8)存储当前使用的半径，another_r存储备用半径
        std::swap(target_state(8), another_r);
    }

    // 检查当前装甲板位置与滤波器预测位置的偏差，判断是否需要重置EKF
    // 1. 提取当前装甲板的三维位置
    Eigen::Vector3d current_p(
        current_armor.pose.position.x, 
        current_armor.pose.position.y, 
        current_armor.pose.position.z
    );
    // 2. 从当前目标状态推断装甲板的预测位置
    Eigen::Vector3d infer_p = getArmorPositionFromState(target_state);
    // 3. 若实际位置与预测位置的欧式距离超过阈值，说明跟踪偏差过大
    if ((current_p - infer_p).norm() > max_match_distance_) {
        // 获取当前状态中存储的机器人半径（装甲板到中心的距离）
        double r = target_state(8);
        // 基于当前装甲板位置和半径重新计算机器人中心坐标
        // xc = 装甲板x坐标 + 半径*cos(偏航角)
        target_state(0) = current_p.x() + r * cos(yaw);
        // yc = 装甲板y坐标 + 半径*sin(偏航角)
        target_state(2) = current_p.y() + r * sin(yaw);
        // za = 当前装甲板的高度
        target_state(4) = current_p.z();
        // 重置EKF的状态为重新计算后的值，避免滤波器发散
        ekf.setState(target_state);
    }
}
```
核心逻辑：针对目标旋转导致的装甲板切换，调整偏航角、高度和半径，并在偏差过大时重置 EKF，避免跟踪失效  
## .项目评估和优化建议
### 结构设计评估
#### 优点  
- 模块划分清晰：项目根据功能不同，明确划分了系统整合框架、视觉算法核心、相机驱动、串口通信、视觉仿真等多个模块，每个模块的核心功能明确
- 层次结构合理：各模块之间存在一定的层次关系，例如rm_vision作为上层框架，整合了下层的rm_auto_aim、相机驱动等子模块
- 接口定义明确：在rm_auto_aim模块中，通过auto_aim_interfaces定义了统一的消息格式，用于跨模块通信，这使得不同模块之间的交互更加规范和清晰
- 仿真 + 实机双支持：有 Unity 仿真环境和相机驱动，支持开发、测试、部署的全流程
#### 不足  
- 配置分散：不同模块的 YAML、URDF、模型文件各自存放，缺少集中管理，容易出现版本不一致
- 相机驱动重复实现：两个驱动代码结构相似，仅 SDK 不同，存在冗余
- 仿真环境与真实差距大：Unity 场景缺少噪声、延迟建模，不利于算法鲁棒性测试
### 可维护性评估  
#### 优点  
- 模块职责边界合理：检测与跟踪分离，驱动与算法解耦
- 消息通信标准化：ROS2 msg 作为主干，降低了模块耦合
-  文档支持较好：rm_vision 模块中有 docs 目录用于存放项目文档与架构图，有助于开发人员快速了解项目整体结构和功能，对于后续的维护和新成员加入非常有帮助
#### 不足  
- 异常处理薄弱：串口断连、CRC 错误等情况缺乏健壮的恢复机制。
- 配置文件管理不够完善：对于不同环境的配置管理未提及，可能导致在不同环境切换时，配置修改容易出错，且不利于配置的版本控制和共享
### 优化建议  
#### 结构设计优化
- 进一步拆分模块：将 rm_auto_aim 中的 auto_aim_bringup 模块进一步拆分，将启动脚本和参数配置分别独立成不同的子模块，使每个模块功能更加单一
- 驱动抽象化：设计 CameraBaseNode，不同 SDK 子类化，减少冗余
- 仿真增强：在 Unity 加入噪声、延迟建模，提升真实性
#### 可维护性优化
- 配置集中处理：在 rm_vision_bringup/config/ 建立统一管理
- 建立统一错误处理机制：建立统一的错误处理框架，定义不同类型的错误码和错误信息格式，各模块按照统一规范进行错误抛出和处理，方便故障排查
  