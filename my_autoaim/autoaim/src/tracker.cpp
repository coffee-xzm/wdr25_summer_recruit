#include "autoaim/tracker.hpp"

namespace autoaim
{
    Tracker::Tracker() : state(SystemState::LOST)
    {
        // 初始化卡尔曼滤波器
        kf = cv::KalmanFilter(state_dim, measure_dim, 0, CV_32F);

        // 状态转移矩阵 A
        // [ 1  0  0  0  0  0 dt  0  0  0  0  0 ]
        // [ 0  1  0  0  0  0  0 dt  0  0  0  0 ]
        // ...
        // [ 0  0  0  0  0  0  1  0  0  0  0  0 ]
        // ...
        float dt = 0.01; // 假设的时间间隔，后续应根据实际帧率差计算
        cv::setIdentity(kf.transitionMatrix);
        for (int i = 0; i < state_dim / 2; i++) {
            kf.transitionMatrix.at<float>(i, i + state_dim / 2) = dt;
        }

        // 测量矩阵 H
        // [ 1 0 0 0 0 0 0 0 0 0 0 0 ]
        // [ 0 1 0 0 0 0 0 0 0 0 0 0 ]
        // ...
        kf.measurementMatrix = cv::Mat::zeros(measure_dim, state_dim, CV_32F);
        for (int i = 0; i < measure_dim; i++) {
            kf.measurementMatrix.at<float>(i, i) = 1;
        }

        // 过程噪声协方差矩阵 Q (根据经验调整)
        cv::setIdentity(kf.processNoiseCov, cv::Scalar(1e-2));

        // 测量噪声协方差矩阵 R (根据经验调整)
        cv::setIdentity(kf.measurementNoiseCov, cv::Scalar(1e-1));
    }

    void Tracker::init(const Armor& armor)
    {
        // 初始化状态
        kf.statePost.at<float>(0) = armor.position.x;
        kf.statePost.at<float>(1) = armor.position.y;
        kf.statePost.at<float>(2) = armor.position.z;
        kf.statePost.at<float>(3) = armor.rvec.x;
        kf.statePost.at<float>(4) = armor.rvec.y;
        kf.statePost.at<float>(5) = armor.rvec.z;
        // 速度初始化为0
        for (int i = 6; i < 12; ++i) {
            kf.statePost.at<float>(i) = 0;
        }
        
        state = SystemState::TRACKING;
    }

    cv::Point3f Tracker::predict()
    {
        cv::Mat prediction = kf.predict();
        state = SystemState::LOST; // 预测后先假设目标丢失，如果update则会更正
        return cv::Point3f(prediction.at<float>(0), prediction.at<float>(1), prediction.at<float>(2));
    }

    void Tracker::update(const Armor& armor)
    {
        cv::Mat measurement = cv::Mat::zeros(measure_dim, 1, CV_32F);
        measurement.at<float>(0) = armor.position.x;
        measurement.at<float>(1) = armor.position.y;
        measurement.at<float>(2) = armor.position.z;
        measurement.at<float>(3) = armor.rvec.x;
        measurement.at<float>(4) = armor.rvec.y;
        measurement.at<float>(5) = armor.rvec.z;

        kf.correct(measurement);
        state = SystemState::TRACKING;
    }

} // namespace autoaim