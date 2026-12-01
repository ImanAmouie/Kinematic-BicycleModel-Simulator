#include "rclcpp/rclcpp.hpp"
#include "viz_interfaces/msg/vehicle_pose.hpp"

#include <cstdlib>
#include <functional> 
#include <ctime>
#include <cmath>

using namespace std::chrono_literals;

class Model:public rclcpp::Node{
    public:
        Model():Node("model_node"){
            this->declare_parameter("QSelector", 1);
            srand(time(nullptr));
            radius_ = minimum_radius_ + (maximum_radius_ - minimum_radius_)* static_cast<float>(rand()) / RAND_MAX;

            position_publisher_ = this->create_publisher<viz_interfaces::msg::VehiclePose>("/vehicle_pose", 10);
            timer_ = this->create_wall_timer(20ms,std::bind(&Model::PositionPublisher, this));
            
            
            RCLCPP_INFO(this->get_logger(),"Model node works.");
            
        }
    private:
    void PositionPublisher(){
        int q_selector = this->get_parameter("QSelector").as_int();
        switch(q_selector){
            case 1:{
                RadiusRotation();
                break;
            }
            case 2:{
                PointToPointNavigation();
                break;
            }
            case 3:{
                SinusoidalPath();
                break;
            }
            default:{
                break;
            }
        }
        position_publisher_ ->publish(position_);
    }
    //Q1
    void RadiusRotation(){
        float delta = atan(wheelbase/radius_);
        position_.theta += dt * tan(delta) * velocity/wheelbase;
        position_.theta = atan2(sin(position_.theta),cos(position_.theta));
        position_.x += dt * velocity * cos(position_.theta);
        position_.y += dt * velocity * sin(position_.theta);
    }
    //Q2
    void PointToPointNavigation(){
        // x_setpoint_ = -7.5f;
        // y_setpoint = -7.5f;


    }
    //Q3   
    void SinusoidalPath(){

    }
    const float wheelbase {0.25f}, velocity {10.0f} , dt{0.02f};

    float x_{0.0f} , y_{0.0f} , psi_ {0.0f};
    float prev_x_ {0.0f} , prev_y_{0.0f};
    float x_setpoint_{0.0f} , y_setpoint_ {0.0f};
    float radius_{0.0f} , minimum_radius_{0.1604f} , /*maximum_radius_{24.99f}*/ maximum_radius_{5.0f};
    viz_interfaces::msg::VehiclePose position_ ;
    rclcpp::Publisher<viz_interfaces::msg::VehiclePose>::SharedPtr position_publisher_;
    rclcpp::TimerBase::SharedPtr timer_ ;

};

int main(int argc, char * argv[]){
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Model>());
    rclcpp::shutdown();
    return 0;
}