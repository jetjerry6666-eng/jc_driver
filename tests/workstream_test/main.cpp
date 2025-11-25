#include "rclcpp/rclcpp.hpp"
#include "guide_robot_vision_msg/msg/pose_rot.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include <cstdio>
#include "encos.h"
#include "time.h"
extern "C" {
#include "ethercat.h"
}

using std::placeholders::_1;

enum State { IDLE, BUSY };


class WorkStreamNode : public rclcpp::Node {
public:
    WorkStreamNode() : Node("work_stream_node"), state_(IDLE) {
        // 其他初始化
        confirm_nod_ = this->create_client<std_srvs::srv::SetBool>("pose_detection/set head_motion_detect");
        // 启动流程
        trigger_subscribe_once();
    }

private:
    State state_;
    std::string last_person_id_;
    rclcpp::Subscription<guide_robot_vision_msg::msg::PoseRot>::SharedPtr confirm_people_;
    rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr confirm_nod_;
    float waist_angle=0;

    void trigger_subscribe_once() {
        // 每次只订阅一次，处理完后销毁订阅
        confirm_people_ = this->create_subscription<guide_robot_vision_msg::msg::PoseRot>(
            "pose_detection/rot_angle", 1,
            std::bind(&WorkStreamNode::person_callback_once, this, _1));
    }

    void person_callback_once(const guide_robot_vision_msg::msg::PoseRot::SharedPtr msg) {
        confirm_people_.reset();

        if (state_ == IDLE) {
            if (!msg->pose_id.empty()) {
                state_ = BUSY;
                last_person_id_ = msg->pose_id;
                waist_control(waist_angle + msg->rot_angle);
                waist_angle = waist_angle + msg->rot_angle;
                wave_control();
                trigger_subscribe_once();
            } else {
                // 空，不处理，回到等待
                state_ = IDLE;
                trigger_subscribe_once();
            }

        } else if (state_ == BUSY) {
            if (msg->pose_id.empty()) {
                state_ = IDLE;
                last_person_id_.clear();
                trigger_subscribe_once();
            } else if (msg->pose_id == last_person_id_) {
                //last_person_id_ = msg->person_id;

                auto request = std::make_shared<std_srvs::srv::SetBool::Request>();

                auto future = confirm_nod_->async_send_request(request,
                    [this](rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture result) {
                        if (result.get()->success) {
                            card_control();
                        } else {
                            state_ = IDLE;
                            //trigger_subscribe_once();
                        }
                        // 等待下一次输入
                        trigger_subscribe_once();
                    });
            } else {
                last_person_id_ = msg->pose_id;
                waist_control(waist_angle + msg->rot_angle);
                waist_angle = waist_angle + msg->rot_angle;
            }
        }
    }

    void waist_control(float angle){}
    void wave_control(){}
    void card_control(){}
};
int init(void)
{
    printf("EtherCAT Master(SOEM) Start:\n");
    const char *ifname = "enP8p1s0";
    ethercat_init(ifname);

    if (ec_slavecount <= 0) {
        printf("未找到从站, 程序退出！");
        return 1;
    } else {
        printf("从站数量： %d\r\n", ec_slavecount);
    }

    ethercat_thread_start();
}

int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);

  init();

  printf("Create Node\r\n");
  auto node = std::make_shared<WorkStreamNode>();
  rclcpp::spin(node);
  printf("OVER\r\n");

  rclcpp::shutdown();
  return 0;
}
