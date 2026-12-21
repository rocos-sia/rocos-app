#pragma once

#include <json.hpp>
#include <cstdint>
#include <string>

namespace rocos::trace {
void scriptStarted(const std::string& script);
void luaResult(int code) noexcept;

// A blocking Lua call has its own request ID. Restore the script's HTTP ID on
// every path, including argument validation exceptions caught by Lua pcall.
class LuaCall {
public:
    LuaCall(const char* name, int line, const nlohmann::json& parameters);
    ~LuaCall();
    LuaCall(const LuaCall&) = delete;
    LuaCall& operator=(const LuaCall&) = delete;
private:
    uint64_t parent_, start_;
    std::string path_;
    int exceptions_;
};
}  // namespace rocos::trace
