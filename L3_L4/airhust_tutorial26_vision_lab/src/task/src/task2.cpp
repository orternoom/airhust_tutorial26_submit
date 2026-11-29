#include <template.h>

#include <clocale>
#include <cstdlib>
#include <iostream>
#include <string>

#include <std_srvs/Trigger.h>

using std::cout;
using std::endl;

/* ============================================================================
 * 板块四 第二关：二维码识别
 *
 * 分工：
 *   C++（本文件）              —— 负责“飞”：起飞、平飞到二维码上方、下降、
 *                                 悬停、调用视觉服务、打印结果、降落
 *   Python（scripts/task2_qr.py）—— 负责“看”：订阅下视相机、解码、把字符串返回
 *
 * 两者之间用 std_srvs/Trigger 服务连起来（和第一关是同一套思路）：
 *   request  : 空的（Trigger 没有请求字段）
 *   response : success = 这次解没解出来
 *              message = 解出来的字符串（失败时是 no_qr / no_frame，方便排查）
 *
 * 整条任务链：
 *   起飞到 ALTITUDE → 平飞到 (1, 0) 二维码正上方 → 下降到 decode_altitude
 *   → 悬停 hover_before_decode 秒 → 调服务拿字符串
 *   →（万一解不出，再降到 decode_altitude_backup 试一轮）→ 在二维码上降落
 * ========================================================================== */

// ---------------------- 任务参数（都能被 config/task2.yaml 覆盖） ----------------------
int mission_num = 0;                 // 状态机当前走到第几步
float if_debug = 1;                  // 1：程序自己切 OFFBOARD 并解锁；0：遥控器切
float err_max = 0.2;                 // 到达判定误差（米）
float decode_altitude = 0.9;         // 第一次识别时下降到的高度（米）
float decode_altitude_backup = 0.7;  // 第一次解不出，再降到这个高度试第二次
float hover_before_decode = 2.0;     // 到位后先悬停几秒再识别，等画面稳定
int decode_retry = 5;                // 解不出来时最多重试几次
std::string vision_service = "/vision/qr_decode";  // 视觉服务名
std::string qr_text;                 // 最终解出来的字符串
int alt_try = 0;                     // 0：用 decode_altitude；1：用备份高度

void print_param()
{
  std::cout << "=== 控制参数 ===" << std::endl;
  std::cout << "err_max: " << err_max << std::endl;
  std::cout << "ALTITUDE: " << ALTITUDE << std::endl;
  std::cout << "decode_altitude: " << decode_altitude << std::endl;
  std::cout << "decode_altitude_backup: " << decode_altitude_backup << std::endl;
  std::cout << "hover_before_decode: " << hover_before_decode << std::endl;
  std::cout << "decode_retry: " << decode_retry << std::endl;
  std::cout << "vision_service: " << vision_service << std::endl;
  std::cout << "if_debug: " << if_debug << std::endl;
  if (if_debug == 1)
    cout << "自动offboard" << std::endl;
  else
    cout << "遥控器offboard" << std::endl;
}

/* 调视觉服务，解不出来就重试。
 *
 * 这里有个新手很容易踩的坑：mavros 的服务调用是阻塞的，服务没返回之前
 * 主循环不会往下走。而 PX4 的 OFFBOARD 模式要求 setpoint 至少 2 Hz 地
 * 持续送进来，超过 0.5 s 收不到就会自动退出 OFFBOARD（表现为掉高度）。
 *
 * 所以：
 *   1) 服务本身要快（Python 那边最多花一两百毫秒）；
 *   2) 两次重试之间不能干等，必须继续 publish setpoint 保持悬停。
 * 下面这个循环就是“边保持悬停边等下一次重试”。
 */
bool recognize_qr(ros::ServiceClient &vision_client, ros::Publisher &setpoint_pub,
                  ros::Rate &rate, std::string &text)
{
  for (int i = 1; i <= decode_retry; ++i)
  {
    std_srvs::Trigger srv;
    if (vision_client.call(srv))
    {
      if (srv.response.success && !srv.response.message.empty())
      {
        text = srv.response.message;
        ROS_INFO("第 %d 次调用识别成功", i);
        return true;
      }
      ROS_WARN("第 %d 次识别失败：%s", i, srv.response.message.c_str());
    }
    else
    {
      ROS_ERROR("第 %d 次调用视觉服务失败，确认 %s 在跑", i, vision_service.c_str());
    }

    // 间隔约 0.5 s（20 Hz × 10 次），期间继续发 setpoint，别让 OFFBOARD 掉线
    for (int k = 0; k < 10 && ros::ok(); ++k)
    {
      setpoint_pub.publish(setpoint_raw);
      ros::spinOnce();
      rate.sleep();
    }
  }
  return false;
}

int main(int argc, char **argv)
{
  // 防止中文输出乱码
  setlocale(LC_ALL, "");

  // 初始化ROS节点
  ros::init(argc, argv, "task2");
  ros::NodeHandle nh;

  // 先读参数，再建服务客户端：服务名是 yaml 里配的
  nh.param<float>("err_max", err_max, 0.2f);
  nh.param<float>("if_debug", if_debug, 1.0f);
  nh.param<float>("decode_altitude", decode_altitude, 0.9f);
  nh.param<float>("decode_altitude_backup", decode_altitude_backup, 0.7f);
  nh.param<float>("hover_before_decode", hover_before_decode, 2.0f);
  nh.param<int>("decode_retry", decode_retry, 5);
  nh.param<std::string>("vision_service", vision_service, "/vision/qr_decode");
  print_param();

  // 订阅mavros相关话题
  ros::Subscriber state_sub = nh.subscribe<mavros_msgs::State>("mavros/state", 10, state_cb);
  ros::Subscriber local_pos_sub = nh.subscribe<nav_msgs::Odometry>("/mavros/local_position/odom", 10, local_pos_cb);

  // 发布无人机多维控制话题
  ros::Publisher mavros_setpoint_pos_pub = nh.advertise<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 100);

  // 创建服务客户端
  ros::ServiceClient arming_client = nh.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");
  ros::ServiceClient set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");

  // 视觉服务客户端：名字和 Python 节点提供的服务名一致
  ros::ServiceClient vision_client = nh.serviceClient<std_srvs::Trigger>(vision_service);

  // 设置话题发布频率，需要大于2Hz，飞控连接有500ms的心跳包
  ros::Rate rate(20);

  ROS_INFO("等待视觉服务 %s ...", vision_service.c_str());
  if (!vision_client.waitForExistence(ros::Duration(10.0)))
  {
    ROS_WARN("视觉服务 10 秒内未上线，识别会失败，检查 launch 里 task2_qr.py 是否起来");
  }

  int choice = 0;
  std::cout << "1 to go on , else to quit" << std::endl;
  std::cin >> choice;
  if (choice != 1)
    return 0;
  ros::spinOnce();
  rate.sleep();

  // 等待连接到飞控
  while (ros::ok() && !current_state.connected)
  {
    ros::spinOnce();
    rate.sleep();
  }

  // 定义客户端变量，设置为offboard模式
  mavros_msgs::SetMode offb_set_mode;
  offb_set_mode.request.custom_mode = "OFFBOARD";

  // 定义客户端变量，请求无人机解锁
  mavros_msgs::CommandBool arm_cmd;
  arm_cmd.request.value = true;

  // 记录当前时间，并赋值给变量last_request
  ros::Time last_request = ros::Time::now();

  // ---------------------------- 起飞（和第一关一样） ----------------------------
  while (ros::ok())
  {
    if (current_state.mode != "OFFBOARD" && (ros::Time::now() - last_request > ros::Duration(3.0)))
    {
      if (if_debug == 1)
      {
        if (set_mode_client.call(offb_set_mode) && offb_set_mode.response.mode_sent)
        {
          ROS_INFO("Offboard enabled");
        }
      }
      else
      {
        ROS_INFO("Waiting for OFFBOARD mode");
      }
      last_request = ros::Time::now();
    }
    else
    {
      if (!current_state.armed && (ros::Time::now() - last_request > ros::Duration(3.0)))
      {
        if (arming_client.call(arm_cmd) && arm_cmd.response.success)
        {
          ROS_INFO("Vehicle armed");
        }
        last_request = ros::Time::now();
      }
    }
    // 当无人机到达起飞点高度后，悬停1秒后进入任务模式
    if (fabs(local_pos.pose.pose.position.z - ALTITUDE) < 0.2)
    {
      if (ros::Time::now() - last_request > ros::Duration(1.0))
      {
        mission_num = 1;
        last_request = ros::Time::now();
        break;
      }
    }

    mission_pos_cruise(0, 0, ALTITUDE, 0, err_max);
    mavros_setpoint_pos_pub.publish(setpoint_raw);
    ros::spinOnce();
    rate.sleep();
  }

  // ---------------------------- 任务状态机 ----------------------------
  while (ros::ok())
  {
    ROS_INFO_THROTTLE(1.0, "mission_num = %d", mission_num);

    switch (mission_num)
    {
    // mission 1: 已经在 ALTITUDE，稳 1 秒再走
    case 1:
      if (mission_pos_cruise(0, 0, ALTITUDE, 0, err_max))
      {
        if (lib_time_record_func(1.0, ros::Time::now()))
        {
          mission_num = 2;
          last_request = ros::Time::now();
        }
      }
      break;

    // mission 2: 平飞到二维码正上方 (1, 0)，高度保持 ALTITUDE
    case 2:
      if (mission_pos_cruise(1.0, 0.0, ALTITUDE, 0, err_max))
      {
        ROS_INFO("已到二维码上方 (1.0, 0.0, %.2f)，准备下降识别", ALTITUDE);
        mission_num = 3;
        last_request = ros::Time::now();
      }
      break;

    // mission 3: 下降到识别高度，让二维码在画面里更大、更好解
    //            第一次用 decode_altitude，解不出再降到 decode_altitude_backup
    case 3:
    {
      float alt = (alt_try == 0) ? decode_altitude : decode_altitude_backup;
      if (mission_pos_cruise(1.0, 0.0, alt, 0, err_max))
      {
        ROS_INFO("已降到识别高度 %.2f m（第 %d 次尝试）", alt, alt_try + 1);
        mission_num = 4;
        last_request = ros::Time::now();
      }
      break;
    }

    // mission 4: 悬停等画面稳定 → 调服务识别 → 打印字符串
    case 4:
      if (hover(hover_before_decode))
      {
        qr_text.clear();
        if (recognize_qr(vision_client, mavros_setpoint_pos_pub, rate, qr_text))
        {
          ROS_INFO("==========================================");
          ROS_INFO("二维码内容: %s", qr_text.c_str());
          ROS_INFO("==========================================");
          std::cout << "二维码内容: " << qr_text << std::endl;
          mission_num = 5;
        }
        else if (alt_try == 0 && decode_altitude_backup > 0.0f &&
                 decode_altitude_backup < decode_altitude - 0.05f)
        {
          // 第一次没解出来：降到备份高度再来一轮
          alt_try = 1;
          ROS_WARN("当前高度解不出二维码，降到 %.2f m 再试一次", decode_altitude_backup);
          mission_num = 3;
        }
        else
        {
          ROS_WARN("两次高度都没解出二维码，先降落（回头查 rqt_image_view 的画面）");
          mission_num = 5;
        }
        last_request = ros::Time::now();
      }
      break;

    // mission 5: 在二维码正上方降落
    case 5:
      if (precision_land())
      {
        mission_num = -1; // 任务结束
        last_request = ros::Time::now();
      }
      break;

    default:
      break;
    }

    mavros_setpoint_pos_pub.publish(setpoint_raw);
    ros::spinOnce();
    rate.sleep();

    if (mission_num == -1)
    {
      ROS_INFO("第二关任务结束");
      return 0;
    }
  }
  return 0;
}
