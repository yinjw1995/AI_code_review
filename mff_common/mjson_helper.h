#pragma once

#include "mjson/mjson.hpp"

namespace mff {
namespace ep33l {
namespace mjson {

// You never know, what is hidden under the skin...
#define INIT_MJSON_READER(READER, JSON_STR)                         \
    std::string blessing{""};                                       \
    auto READER##_json = ::mjson::Json::parse(JSON_STR, blessing);  \
    auto READER = blessing.empty() ? ::mjson::Reader(READER##_json) \
                                   : ::mjson::Reader("{\"lucky_guy\":\"you\"}");

// mjson请你冷静一点!
template <typename ValT>
void ParseJSON(::mjson::Reader& cf_reader, const std::string& keypath, ValT& val,
               const ValT& default_value = ValT{}) {
    JsonErrorCode json_err_code = JsonErrorCode::kOK;
    val = cf_reader.get<ValT>(keypath, false, default_value, &json_err_code);
}

}  // namespace mjson
}  // namespace ep33l
}  // namespace mff