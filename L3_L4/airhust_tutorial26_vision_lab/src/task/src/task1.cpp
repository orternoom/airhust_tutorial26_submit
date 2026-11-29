#include <template.h>

#include <clocale>
#include <cstdlib>
#include <iostream>
#include <std_srvs/Trigger.h>

using std::cout;
using std::endl;

// 全局变量定义
int mission_num = 0;
float if_debug = 0;
float err_max = 0.2;
void print_param()
{
  std::cout << "=== 控制参数 ===" << std::endl;
  std::cout << "err_max: " << err_max << std::endl;
  std::cout << "ALTITUDE: " << ALTITUDE << std::endl;
  std::cout << "if_debug: " << if_debug << std::endl;
  if(if_debug == 1) cout << "自动offboard" << std::endl;
  else cout << "遥控器offboard" << std::endl;
}


int main(int argc, char **argv)
{
  // 防止中文输出乱码
  setlocale(LC_ALL, "");

  // 初始化ROS节点
  ros::init(argc, argv, "task1");
  ros::NodeHandle nh;

  // 订阅mavros相关话题
  ros::Subscriber state_sub = nh.subscribe<mavros_msgs::State>("mavros/state", 10, state_cb);
  ros::Subscriber local_pos_sub = nh.subscribe<nav_msgs::Odometry>("/mavros/local_position/odom", 10, local_pos_cb);

  // 发布无人机多维控制话题
  ros::Publisher mavros_setpoint_pos_pub = nh.advertise<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 100);

  // 创建服务客户端
  ros::ServiceClient arming_client = nh.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");
  ros::ServiceClient set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");
  
  ros::ServiceClient vision_client = nh.serviceClient<std_srvs::Trigger>("/vision/recognize");

  // 设置话题发布频率，需要大于2Hz，飞控连接有500ms的心跳包
  ros::Rate rate(20);

  // 参数读取

  nh.param<float>("err_max", err_max, 0);
  nh.param<float>("if_debug", if_debug, 0);
  print_param();

  ROS_INFO("等待视觉服务 /vision/recognize ...");
  if (!vision_client.waitForExistence(ros::Duration(10.0))) {
      ROS_WARN("视觉服务 10 秒内未上线，识别将失败");
  }

  
  int choice = 0;
  std::cout << "1 to go on , else to quit" << std::endl;
  std::cin >> choice;
  if (choice != 1) return 0;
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

  while (ros::ok())
  {
    if (current_state.mode != "OFFBOARD" && (ros::Time::now() - last_request > ros::Duration(3.0)))
    {
      if(if_debug == 1)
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
    // 当无人机到达起飞点高度后，悬停3秒后进入任务模式，提高视觉效果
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
  

  while (ros::ok())
  {
    ROS_INFO_THROTTLE(1.0, "mission_num = %d", mission_num);
    
    switch (mission_num)
    {
      // mission1: 起飞
      case 1:
        if (mission_pos_cruise(0, 0, ALTITUDE, 0, err_max))
        {
          if(lib_time_record_func(1.0, ros::Time::now()))
          {
            mission_num = 2;
            last_request = ros::Time::now();
          } 
        }
	    else if(ros::Time::now() - last_request >= ros::Duration(3.0))
        {
          mission_num = 2;
          last_request = ros::Time::now();
          lib_time_init_flag = true;
        }
        break;

      //
      case 2:
        if (mission_pos_cruise(1.0, -1.0, ALTITUDE, 0, err_max))
        {
          if(hover(2.0))
          {
            std_srvs::Trigger srv;
            if (vision_client.call(srv))
            {
              if (srv.response.success)
                ROS_INFO("【红点上方】识别到: %s", srv.response.message.c_str());
              else
                ROS_WARN("【红点上方】没识别到: %s", srv.response.message.c_str());
            }
            else {ROS_ERROR("视觉服务调用失败");}
            mission_num = 3;
            last_request = ros::Time::now();
          }
        }
        break;
    
      //
      case 3:
        if(mission_pos_cruise(1.0, 0.0, ALTITUDE, 0, err_max))
        {
          if(hover(2.0))
          {
            std_srvs::Trigger srv;
            if (vision_client.call(srv))
            {
              if (srv.response.success)
                ROS_INFO("【绿点上方】识别到: %s", srv.response.message.c_str());
              else
                ROS_WARN("【绿点上方】没识别到: %s", srv.response.message.c_str());
            }
            else {ROS_ERROR("视觉服务调用失败");}
            mission_num = 4;
            last_request = ros::Time::now();
          }
        }
        break;

      //
      case 4:
        if(mission_pos_cruise(1.0, 1.0, ALTITUDE, 0, err_max))
        {
          if(hover(2.0))
          {
            std_srvs::Trigger srv;
            if (vision_client.call(srv))
            {
              if (srv.response.success)
                ROS_INFO("【蓝点上方】识别到: %s", srv.response.message.c_str());
              else
                ROS_WARN("【蓝点上方】没识别到: %s", srv.response.message.c_str());
            }
            else {ROS_ERROR("视觉服务调用失败");}
            mission_num = 5;
            last_request = ros::Time::now();
          }
        }
        break;

      //降落
        case 5:
        if(precision_land())
        {
          mission_num = -1; // 任务结束
          last_request = ros::Time::now();
        }
        break;
    }
    mavros_setpoint_pos_pub.publish(setpoint_raw);
    ros::spinOnce();
    rate.sleep();
    
    if(mission_num == -1) 
    {
      exit(0);
    }
  }
  return 0;
}


