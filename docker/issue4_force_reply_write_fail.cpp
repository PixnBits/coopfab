// SPDX-License-Identifier: Apache-2.0
// Test-only interposition. Off unless COOPFAB_FORCE_REPLY_WRITE_FAIL is set
// to a value other than empty or 0.
//
// DataWriter::write(void*, WriteParams&) is a non-virtual export, and
// rmw_fastrtps calls it for service replies. LD_PRELOAD of this file makes
// that call return false for ROS 2 reply topics (name contains "rr/" and
// ends with "Reply"). Request topics and ordinary publishes are unchanged.
// write(void*) and write_w_timestamp are not interposed.

#include <fastdds/dds/publisher/DataWriter.hpp>
#include <fastdds/dds/topic/Topic.hpp>

#include <dlfcn.h>

#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>

namespace {

using WriteFn = bool (*)(
  eprosima::fastdds::dds::DataWriter *,
  void *,
  eprosima::fastrtps::rtps::WriteParams &);
using GetTopicFn = eprosima::fastdds::dds::Topic * (*)(const eprosima::fastdds::dds::DataWriter *);

WriteFn real_write()
{
  static WriteFn fn = reinterpret_cast<WriteFn>(dlsym(
    RTLD_NEXT,
    "_ZN8eprosima7fastdds3dds10DataWriter5writeEPvRNS_8fastrtps4rtps11WriteParamsE"));
  return fn;
}

GetTopicFn real_get_topic()
{
  // Resolved at call time so this library loads into processes that do not
  // link Fast DDS. const DataWriter::get_topic().
  static GetTopicFn fn = reinterpret_cast<GetTopicFn>(dlsym(
    RTLD_DEFAULT,
    "_ZNK8eprosima7fastdds3dds10DataWriter9get_topicEv"));
  return fn;
}

bool force_enabled()
{
  const char * value = std::getenv("COOPFAB_FORCE_REPLY_WRITE_FAIL");
  return value != nullptr && value[0] != '\0' && std::strcmp(value, "0") != 0;
}

bool is_service_reply(const std::string & name)
{
  const std::string suffix = "Reply";
  if (name.size() < suffix.size()) {
    return false;
  }
  if (name.compare(name.size() - suffix.size(), suffix.size(), suffix) != 0) {
    return false;
  }
  return name.find("rr/") != std::string::npos;
}

}  // namespace

bool eprosima::fastdds::dds::DataWriter::write(
  void * data,
  eprosima::fastrtps::rtps::WriteParams & params)
{
  if (force_enabled()) {
    GetTopicFn get_topic_fn = real_get_topic();
    Topic * topic = get_topic_fn != nullptr ? get_topic_fn(this) : nullptr;
    if (topic != nullptr && is_service_reply(topic->get_name())) {
      std::cerr << "COOPFAB_FORCE_REPLY_WRITE_FAIL topic=" << topic->get_name() << std::endl;
      return false;
    }
  }
  WriteFn real = real_write();
  if (real == nullptr) {
    std::cerr << "COOPFAB_FORCE_REPLY_WRITE_FAIL missing real write" << std::endl;
    return false;
  }
  return real(this, data, params);
}
