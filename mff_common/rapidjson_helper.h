#pragma once
#include "rapidjson/document.h"
#include "rapidjson/writer.h"
#include "rapidjson/stringbuffer.h"

#include <vector>
#include <string>
#include <sstream>
#include <regex.h>

#include <type_traits>
#include <typeinfo>

namespace mff {
namespace ep33l {
namespace rjson {

template <typename T>
struct is_std_vector : std::false_type {};

template <typename KT>
struct is_std_vector<std::vector<KT>> : std::true_type {};

inline std::vector<std::string> SplitByDot(const std::string& str) {
    std::vector<std::string> lines;
    std::string line;
    for (const char& ch : str) {
        if ('.' == ch) {
            lines.push_back(line);
            line.clear();
        } else {
            line.push_back(ch);
        }
    }
    if (!line.empty()) {
        lines.push_back(line);
    }
    return lines;
}

// inline std::vector<std::string> SplitByDotRegx(const std::string& str) {
//     std::regex r("\\.");
//     std::sregex_token_iterator tokens(str.begin(), str.end(), r, -1);
//     std::sregex_token_iterator end;
//     std::vector<std::string> lines;
//     for (; tokens != end; ++tokens) lines.emplace_back(*tokens);
//     return lines;  // iterates through the matches to fill the vector
// }

// inline std::vector<std::string> SplitByDotSS(const std::string& str) {
//     std::istringstream iss(str);
//     std::vector<std::string> lines;
//     std::string item;
//     while (std::getline(iss, item, '.')) {
//         lines.emplace_back(item);
//     }
//     return lines;
// }

// JSON_STR must be a std::string
#define INIT_RJSON_READER(READER, JSON_STR)                                   \
    auto READER##_doc = std::make_shared<rapidjson::Document>();              \
    std::vector<char> READER##temp_buffer;                                    \
    READER##temp_buffer.resize(JSON_STR.size() + 1);                          \
    std::copy(JSON_STR.begin(), JSON_STR.end(), READER##temp_buffer.begin()); \
    READER##temp_buffer.back() = '\0';                                        \
    if (READER##_doc->ParseInsitu(&READER##temp_buffer[0]).HasParseError()) { \
        MFF_LOG_ERROR("Json (%s) parse failed.", JSON_STR.data());            \
    } else {                                                                  \
        rapidjson::Document* READER = READER##_doc.get();
#define END_RJSON_READER() }
/*
#define INIT_RJSON_READER_STR(READER, JSON_STR)                                             \
    auto READER##_doc = std::make_shared<rapidjson::Document>();                            \
    std::string READER##temp_buffer{JSON_STR}; \
    if (READER##_doc->ParseInsitu(const_cast<char*>(READER##temp_buffer.data())).HasParseError()) {\
        MFF_LOG_ERROR("Json (%s) parse failed.", JSON_STR.data());                          \
    } else {                                                                                \
        rapidjson::Document* READER = READER##_doc.get();
#define INIT_RJSON_READER_CONST(READER, JSON_STR)                                \
    auto READER##_doc = std::make_shared<rapidjson::Document>();                 \
    if (READER##_doc->Parse(JSON_STR.data(), JSON_STR.size()).HasParseError()) { \
        MFF_LOG_ERROR("Json (%s) parse failed.", JSON_STR.data());               \
    } else {                                                                     \
        rapidjson::Document* READER = READER##_doc.get();
*/

template <typename ValT, typename std::enable_if<std::is_same<ValT, bool>::value, int>::type = 0>
ValT ParseBasicType(const rapidjson::Value* json_val, const ValT& default_value = false) {
    if (json_val->IsBool()) {
        return json_val->GetBool();
    } else {
        return default_value;
    }
}

template <typename ValT, typename std::enable_if<std::is_same<ValT, float>::value, int>::type = 0>
ValT ParseBasicType(const rapidjson::Value* json_val, const ValT& default_value = 0.0) {
    if (json_val->IsFloat()) {
        return json_val->GetFloat();
    } else {
        return default_value;
    }
}

template <typename ValT, typename std::enable_if<std::is_same<ValT, double>::value, int>::type = 0>
ValT ParseBasicType(const rapidjson::Value* json_val, const ValT& default_value = 0.0) {
    if (json_val->IsDouble()) {
        return json_val->GetDouble();
    } else {
        return default_value;
    }
}

template <typename ValT,
          typename std::enable_if<std::is_same<ValT, uint64_t>::value, int>::type = 0>
ValT ParseBasicType(const rapidjson::Value* json_val, const ValT& default_value = 0) {
    if (json_val->IsUint64()) {
        return json_val->GetUint64();
    } else {
        return default_value;
    }
}

template <typename ValT, typename std::enable_if<std::is_same<ValT, int64_t>::value, int>::type = 0>
ValT ParseBasicType(const rapidjson::Value* json_val, const ValT& default_value = 0) {
    if (json_val->IsInt64()) {
        return json_val->GetInt64();
    } else {
        return default_value;
    }
}

template <typename ValT,
          typename std::enable_if<std::is_same<ValT, std::string>::value, int>::type = 0>
ValT ParseBasicType(const rapidjson::Value* json_val, const ValT& default_value = 0) {
    if (json_val->IsString()) {
        const char* str = json_val->GetString();
        if(!str){
            return default_value;
        } else {
            return std::string(str);
        }
    } else if (json_val->IsObject()) {
        rapidjson::StringBuffer str_buffer;
        rapidjson::Writer<rapidjson::StringBuffer> writer(str_buffer);
        json_val->Accept(writer);
        const char* str = str_buffer.GetString();
        if(!str){
            return default_value;
        } else {
            return std::string(str);
        }
    } else {
        return default_value;
    }
}

template <typename ValT, typename std::enable_if<(std::is_same<ValT, uint8_t>::value ||
                                                  std::is_same<ValT, uint16_t>::value ||
                                                  std::is_same<ValT, uint32_t>::value),
                                                 int>::type = 0>
ValT ParseBasicType(const rapidjson::Value* json_val, const ValT& default_value = ValT{}) {
    if (json_val->IsUint()) {
        return ValT(json_val->GetUint());
    } else {
        return default_value;
    }
}

template <typename ValT, typename std::enable_if<(std::is_same<ValT, int8_t>::value ||
                                                  std::is_same<ValT, int16_t>::value ||
                                                  std::is_same<ValT, int32_t>::value),
                                                 int>::type = 0>
ValT ParseBasicType(const rapidjson::Value* json_val, const ValT& default_value = ValT{}) {
    if (json_val->IsInt()) {
        return ValT(json_val->GetInt());
    } else {
        return default_value;
    }
}

template <typename ValT, typename std::enable_if<(!std::is_integral<ValT>::value &&
                                                  !std::is_floating_point<ValT>::value &&
                                                  !std::is_same<ValT, std::string>::value),
                                                 int>::type = 0>
ValT ParseBasicType(const rapidjson::Value* json_val, const ValT& default_value = ValT{}) {
    return default_value;
}

inline const rapidjson::Value* FindKey(const rapidjson::Value* root, const std::string& keypath) {
    if (keypath.size() == 0) return root;

    auto keys = SplitByDot(keypath);
    const rapidjson::Value* result = root;
    for (const auto& key : keys) {
        if (!result->IsObject()) {
            result = nullptr;
            break;
        };
        auto itr = result->FindMember(key.data());
        if (itr != result->MemberEnd()) {
            result = &(itr->value);
        } else {
            result = nullptr;
            break;
        }
    }
    return result;
}

inline bool HasKey(const rapidjson::Value* root, const std::string& keypath) {
    const rapidjson::Value* result = FindKey(root, keypath);
    return result != nullptr;
}

// parse array, but only for array of basic type or string
template <typename ValT,
          typename std::enable_if<(is_std_vector<ValT>::value &&
                                   (!std::is_class<typename ValT::value_type>::value ||
                                    std::is_same<typename ValT::value_type, std::string>::value)),
                                  int>::type = 0>
void ParseJSON(const rapidjson::Document* document, const std::string& keypath, ValT& val,
               const ValT& default_value = ValT{}) {
    const rapidjson::Value* result = FindKey(document, keypath);
    if (result && result->IsArray()) {
        for (unsigned idx = 0; idx < result->Size(); idx++) {
            val.emplace_back(ParseBasicType<typename ValT::value_type>(&((*result)[idx])));
        }
    } else {
        val = default_value;
    }
}

// parse basic type
template <typename ValT, typename std::enable_if<(!std::is_class<ValT>::value),
                                                 int>::type = 0>
void ParseJSON(const rapidjson::Document* document, const std::string& keypath, ValT& val,
               const ValT& default_value = ValT{}) {
    const rapidjson::Value* result = FindKey(document, keypath);
    if (result && !result->IsArray() && !result->IsObject()) {
        val = ParseBasicType<ValT>(result, default_value);
    } else {
        val = default_value;
    }
}

// parse string type
template <typename ValT, typename std::enable_if<(std::is_same<ValT, std::string>::value),
                                                 int>::type = 0>
void ParseJSON(const rapidjson::Document* document, const std::string& keypath, ValT& val,
               const ValT& default_value = ValT{}) {
    const rapidjson::Value* result = FindKey(document, keypath);
    if (result && !result->IsArray()) {
        val = ParseBasicType<ValT>(result, default_value);
    } else {
        val = default_value;
    }
}

}  // namespace rjson
}  // namespace ep33l
}  // namespace mff