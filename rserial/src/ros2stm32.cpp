#include <Eigen/Core>
#include <Eigen/Geometry>
#include <iomanip>
#include <iostream>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <serial/serial.h>
#include <sstream>

serial::Serial sp; // 创建一个serial对象

const unsigned char ender[2] = { 0x0d, 0x0a };
const unsigned char header[2] = { 0x55, 0xaa };

// 发送电机数据
union sendData {
    short d;
    unsigned char data[2];
} rotateVol;

// 接收转速数据
union receiveData {
    short d;
    unsigned char data[2];
} rotateAct;

void Serial_Init()
{

    serial::Timeout to = serial::Timeout::simpleTimeout(50); // 创建timeout
    // serial::parity_t pt = serial::parity_t::parity_none; // 创建校验位为0位
    // serial::bytesize_t bt = serial::bytesize_t::eightbits; // 创建发送字节数为8位
    // serial::flowcontrol_t ft = serial::flowcontrol_t::flowcontrol_none; // 创建数据流控制，不使用
    // serial::stopbits_t st = serial::stopbits_t::stopbits_one; // 创建终止位为1位

    sp.setPort("/dev/ttyUSB0"); // 设置要打开的串口名称
    sp.setBaudrate(115200); // 设置串口通信的波特率
    // sp.setParity(pt); // 设置校验位
    // sp.setBytesize(bt); // 设置发送字节数
    // sp.setFlowcontrol(ft); // 设置数据流控制
    // sp.setStopbits(st); // 设置终止位

    sp.setTimeout(to); // 串口设置timeout

    try {
        // 打开串口
        sp.open();
    } catch (serial::IOException& e) {
        ROS_ERROR_STREAM("Unable to open port.");
        return;
    }
}

// 收取数据 约定数据格式
int16_t rVel;
uint8_t rVel_H;
uint8_t rVel_L;
int rAngle_mid;
float rAngle;
uint8_t rAngle_H;
uint8_t rAngle_L;
bool ReceiveSTM32(void)
{
    unsigned char buf[1024] = { 0 };
    int n; // 信息长度

    size_t Receive_N = sp.available(); // 获取缓冲区内的字节数
    if (Receive_N != 0) {
        n = sp.read(buf, Receive_N); // 读出数据

        // 检查信息尾
        if (buf[0] != header[1]) {
            ROS_ERROR("Received message header error!");
            return false;
        }
        if (buf[7] != ender[1]) {
            ROS_ERROR("Received message header error!");
            return false;
        }

        rVel_H = buf[3];
        rVel_L = buf[4];
        rAngle_H = buf[5];
        rAngle_L = buf[6];
        Receive_N = 0;
        ROS_INFO("%d, %d, %d, %d, %d, %d, %d, %d,,%d!\n", buf[0], buf[1], buf[2], buf[3], buf[4], buf[5], buf[6], buf[7], Receive_N);

        return true;
    } else {
        return false;
    }
}
int punishment_mode = 0;
void SendSTM32(void)
{
    unsigned char buf[8] = { 0 }; // 发送数组
    int i, length = 8;

    // 设置消息头
    // for (i = 0; i < 2; i++)
    //     buf[i] = header[i]; // buf[0]  buf[1]

    // 卓奇版协议
    // 共8位
    //[0] 模式位 0啥也不是 1速度模式 2角度振荡模式 3角度固定模式
    //[1] 速度位 给rSpeedWant
    //[2] 角度振荡位 给rAngleTarget
    //[3] 角度固定位 给rAngleWant
    if (punishment_mode == 0) {
        buf[0] = 1;
        buf[1] = 15;
        buf[2] = 0;
    }
    if (punishment_mode == 1) {
        buf[0] = 2;
        buf[1] = 15;
        buf[2] = 45;
    }
    if (punishment_mode == 2) {
        buf[0] = 2;
        buf[1] = 0;
        buf[2] = 0;
    }
    buf[3] = 0;
    buf[4] = 0;
    buf[5] = 0;
    buf[6] = 0;
    buf[length - 1] = ender[1];

    // 通过串口下发数据
    sp.write(buf, length);
}

class encoder2alpha {
private:
    ros::NodeHandle nh;
    // ros::Publisher pub;
    ros::Publisher encoder_pub;
    nav_msgs::Odometry encoder_vel;

public:
    encoder2alpha()
    {
        encoder_pub = nh.advertise<nav_msgs::Odometry>("/encoder", 1);
    }
    ~encoder2alpha() { }

    Eigen::Quaterniond euler2Quaternion(const double roll, const double pitch, const double yaw);
    bool encoderPub();
    float msp(double x, double in_min, double in_max, double out_min, double out_max);
    int turn_dataYaw(int decimal1, int decimal2);
};

float encoder2alpha::msp(double x, double in_min, double in_max, double out_min, double out_max) // 映射函数
{
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

Eigen::Quaterniond encoder2alpha::euler2Quaternion(const double roll, const double pitch, const double yaw)
{
    Eigen::AngleAxisd rollAngle(roll, Eigen::Vector3d::UnitZ());
    Eigen::AngleAxisd yawAngle(yaw, Eigen::Vector3d::UnitY());
    Eigen::AngleAxisd pitchAngle(pitch, Eigen::Vector3d::UnitX());

    Eigen::Quaterniond q = rollAngle * yawAngle * pitchAngle;
    std::cout << "Euler2Quaternion result is:" << std::endl;
    std::cout << "x = " << q.x() << std::endl;
    std::cout << "y = " << q.y() << std::endl;
    std::cout << "z = " << q.z() << std::endl;
    std::cout << "w = " << q.w() << std::endl;
    return q;
}

int encoder2alpha::turn_dataYaw(int decimal1, int decimal2)
{
    // 将十进制数转换为十六进制
    std::stringstream ss1;
    ss1 << std::hex << std::setfill('0') << std::setw(2) << ((unsigned)decimal1 & 0xFF);
    std::stringstream ss2;
    ss2 << std::hex << std::setfill('0') << std::setw(2) << ((unsigned)decimal2 & 0xFF);

    std::string hex1 = ss1.str();
    std::string hex2 = ss2.str();

    // 合并十六进制数
    std::string combinedHex = hex1 + hex2;

    // 将合并后的十六进制数转换回十进制
    unsigned int combinedDecimal;
    std::stringstream ss3;
    ss3 << std::hex << combinedHex;
    ss3 >> combinedDecimal;

    // std::cout << "合并后的十六进制数为: " << combinedHex << std::endl;
    // std::cout << "对应的十进制数为: " << combinedDecimal << std::endl;
    return combinedDecimal;
}

ros::Time timestamp;
bool encoder2alpha::encoderPub()
{
    if (ReceiveSTM32()) {
        timestamp = ros::Time::now();

        rVel = (rVel_H << 8) || (rVel_L);
        // rAngle_mid = (rAngle_H << 8) || (rAngle_L);
        ROS_INFO("rAngle_H = %x, rAngle_L =%x\n", rAngle_H, rAngle_L);
        rAngle_mid = turn_dataYaw((int)rAngle_H, (int)rAngle_L);
        rAngle = encoder2alpha::msp(rAngle_mid, 0, 8191, -3.1415926, 3.1415926);
        ROS_INFO("rAngle = %lf\n", rAngle);
        Eigen::Quaterniond q_yaw = encoder2alpha::euler2Quaternion(0, 0, rAngle);
        encoder_vel.header.stamp = timestamp;
        encoder_vel.pose.pose.orientation.w = q_yaw.w();
        encoder_vel.pose.pose.orientation.x = q_yaw.x();
        encoder_vel.pose.pose.orientation.y = q_yaw.y();
        encoder_vel.pose.pose.orientation.z = q_yaw.z();

        encoder_pub.publish(encoder_vel);
        return 1;
    }
}

int punishment_count = 0;
int main(int argc, char* argv[])
{
    setlocale(LC_ALL, "");
    Serial_Init();
    ros::init(argc, argv, "ros2stm32");
    encoder2alpha Ee;

    while (ros::ok()) {
        SendSTM32();
        if (Ee.encoderPub()) {
            ROS_INFO("goodPub");
            punishment_count++;
            std::cout << "punishment_count = " << punishment_count << std::endl;
        }
        if (punishment_count > 770 && punishment_count <= 950)
            punishment_mode = 1;
        else if (punishment_count > 950)
            punishment_mode = 2;

        ros::Duration(0.01).sleep();
        ros::spinOnce();
    }

    return 0;
}