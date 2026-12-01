#include "rclcpp/rclcpp.hpp"
#include "viz_interfaces/msg/vehicle_pose.hpp"

#include <cstdlib>
#include <functional> 
#include <ctime>
#include <cmath>
#include <algorithm>

using namespace std::chrono_literals;

class Model:public rclcpp::Node{
    public:
        Model():Node("model_node"){
            this->declare_parameter("Selector", 2);
            srand(time(nullptr));

            radius_ = minimum_radius_ + (maximum_radius_ - minimum_radius_)* static_cast<float>(rand()) / RAND_MAX;
            // x_setpoint_ = -10.0f + 20.0f* static_cast<float>(rand()) / RAND_MAX;
            // y_setpoint_ = -10.0f + 20.0f* static_cast<float>(rand()) / RAND_MAX;
            x_setpoint_ = 0.15f;
            y_setpoint_ = 0.15f;
            position_publisher_ = this->create_publisher<viz_interfaces::msg::VehiclePose>("/vehicle_pose", 10);
            timer_ = this->create_wall_timer(20ms,std::bind(&Model::PositionPublisher, this));
            generator_timer_ = this->create_wall_timer(4000ms,std::bind(&Model::NumberGenerator, this));
            
            
            RCLCPP_INFO(this->get_logger(),"Model node works.");
        }
    private:
        void NumberGenerator(){
            //radius_ = minimum_radius_ + (maximum_radius_ - minimum_radius_)* static_cast<float>(rand()) / RAND_MAX;
            // x_setpoint_ = -10.0f + 20.0f* static_cast<float>(rand()) / RAND_MAX;
            // y_setpoint_ = -10.0f + 20.0f* static_cast<float>(rand()) / RAND_MAX;
            RCLCPP_INFO(this->get_logger(),"Radius: %f , X: %f , Y: %f",radius_ , x_setpoint_ , y_setpoint_);
        }
        void PositionPublisher(){
            int q_selector = this->get_parameter("Selector").as_int();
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
        void KinematicBicycleModel(){
            const float theta = position_.theta;
            position_.x += dt * velocity * cos(theta);
            position_.y += dt * velocity * sin(theta);
            position_.theta += dt * velocity / wheelbase * tan(delta);
            position_.theta = atan2(sin(position_.theta), cos(position_.theta));
        }
        //Q1
        void RadiusRotation(){
            delta = atan(wheelbase/radius_);
            velocity = max_velocity;
            KinematicBicycleModel();
        }
        //Q2
        void PointToPointNavigation(){
            velocity = max_velocity;
            const float dx = x_setpoint_ - position_.x;
            const float dy = y_setpoint_ - position_.y;
            float Ld = sqrt(dx*dx + dy*dy);
            if(std::fabs(position_.x-x_setpoint_)<=0.02f && std::fabs(position_.y - y_setpoint_)<=0.02f){
                velocity = 0.0f;
                return;
            }
            float alpha = atan2(dy, dx) - position_.theta;
            alpha = atan2(sin(alpha), cos(alpha));
            //if(std::fabs(alpha) > M_PI/2.0f ) velocity = -max_velocity;
            Ld = std::min(Ld, Ld_max);
            const float k = 2*sin(alpha)/Ld;
            delta = atan(wheelbase*k);
            delta = std::clamp(delta,-max_steering_angle,max_steering_angle);
            KinematicBicycleModel();
        }
        //Q3   
        void SinusoidalPath(){
            if(position_.x > 10.0f) dir_ = -1.0f;
            else if(position_.x < -10.0f) dir_ = 1.0f;
            const float w = 2.0f*M_PI/wavelength_;
            const float tx = position_.x + dir_*Ld_max;
            const float ty = amplitude_*sin(w*tx);
            const float dx = tx - position_.x;
            const float dy = ty - position_.y;
            float Ld = sqrt(dx*dx + dy*dy);
            float alpha = atan2(dy, dx) - position_.theta;
            alpha = atan2(sin(alpha), cos(alpha));
            if(std::fabs(alpha) > M_PI/2.0f ) velocity = -max_velocity;
            else velocity = max_velocity;
            Ld = std::min(Ld, Ld_max);
            const float k = 2*sin(alpha)/Ld;
            delta = atan(wheelbase*k);
            delta = std::clamp(delta,-max_steering_angle,max_steering_angle);
            KinematicBicycleModel();
        }
        const float wheelbase {0.25f}, dt{0.02f};
        const float max_steering_angle{0.698f}, max_velocity {8.0};
        const float Ld_max{3.0f};
        const float amplitude_{3.0f}, wavelength_{10.0f};
        float dir_{1.0f};
        float velocity{0.0f} , delta{0.0f};
        float x_setpoint_{0.0f} , y_setpoint_ {0.0f};
        float radius_{0.0f} , minimum_radius_{0.14433f} , /*maximum_radius_{24.99f}*/ maximum_radius_{5.0f};

        viz_interfaces::msg::VehiclePose position_ ;

        rclcpp::Publisher<viz_interfaces::msg::VehiclePose>::SharedPtr position_publisher_;
        rclcpp::TimerBase::SharedPtr timer_ ;
        rclcpp::TimerBase::SharedPtr generator_timer_ ;
};
int main(int argc, char * argv[]){
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Model>());
    rclcpp::shutdown();
    return 0;
}