#include "global_path_planner.hpp"
#include <nlohmann/json.hpp>
#include <iostream>
#include <opencv2/imgcodecs.hpp>
using nlohmann::json;
int main(){try{
 json j;std::cin>>j;GlobalPlannerConfig c;c.resize_scale=1.;
 c.minimum_clearance_m=j.at("clearance_m");c.inflation_radius_m=j.value("inflation_radius_m",c.minimum_clearance_m);c.inflation_cost_weight=j.value("inflation_cost_weight",1U);
 if(c.inflation_radius_m<c.minimum_clearance_m)throw std::invalid_argument("Soft inflation radius must cover hard clearance");
 c.endpoint_safety_policy=EndpointSafetyPolicy::kReject;
 GlobalPathPlanner p(c);auto prep=p.loadMap(j.at("image").get<std::string>(),j.at("metadata").get<std::string>());
 if(!prep.success()){std::cout<<json{{"success",false},{"status",toString(prep.status)},{"message",prep.message}};return 2;}
 if(j.contains("navigation_output"))cv::imwrite(j["navigation_output"].get<std::string>(),p.navigationMap().occupancy);
 GlobalPlanRequest q;q.start={j["start"][0],j["start"][1]};q.goal={j["goal"][0],j["goal"][1]};auto r=p.plan(q);
 json path=json::array();for(auto v:r.waypoint_grid_path)path.push_back({v.x,v.y});
 std::cout<<json{{"success",r.success()},{"status",toString(r.status)},{"message",r.message},{"waypoints_grid",path},{"planning_ms",r.planning_time_ms},{"length_m",r.waypoint_quality.length_m},{"clearance_m",r.waypoint_quality.min_obstacle_clearance_m}};return r.success()?0:3;
 }catch(const std::exception&e){std::cout<<json{{"success",false},{"message",e.what()}};return 1;}}
