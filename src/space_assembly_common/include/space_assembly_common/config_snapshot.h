#pragma once
#include <fstream>
#include <stdexcept>
#include <ros/ros.h>
namespace space_assembly_common {
inline void saveLoadedConfig(const std::string &directory) {
  XmlRpc::XmlRpcValue config;
  if (!ros::param::get("/space_assembly/recording_config", config))
    throw std::runtime_error("Cannot snapshot loaded experiment configuration");
  config["evaluation_origin"] = "male_interface";
  std::ofstream out(directory + "/loaded_parameters.xml");
  out << "<?xml version=\"1.0\"?>\n<methodResponse><params><param>"
      << config.toXml() << "</param></params></methodResponse>\n";
  out.close();
  if (!out) throw std::runtime_error("Cannot write loaded configuration snapshot");
}
}
