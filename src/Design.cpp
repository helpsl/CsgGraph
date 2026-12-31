#include <CsgGraph/Design.hpp>

#include <nlohmann/json.hpp>

#include <lua.h>
#include <luacode.h>
#include <lualib.h>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <format>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <unordered_map>

using json = nlohmann::json;

namespace csg {

namespace {

// ------------------------------------------------------------------ canonical JSON

void WriteCanonicalNumber(std::string& out, double x) {
    if (std::trunc(x) == x && std::fabs(x) < 9007199254740992.0) { // integral: no ".0", and -0 is 0
        out += std::to_string(static_cast<long long>(x));
        return;
    }
    char buffer[32];
    auto [end, ec] = std::to_chars(buffer, buffer + sizeof buffer, x); // shortest round trip
    out.append(buffer, end);
}

void WriteCanonical(std::string& out, const json& j) {
    switch (j.type()) {
    case json::value_t::object: {
        out += '{';
        bool first = true;
        for (const auto& [key, value] : j.items()) { // nlohmann's object is a std::map: sorted
            if (!first)
                out += ',';
            first = false;
            out += json(key).dump();
            out += ':';
            WriteCanonical(out, value);
        }
        out += '}';
        break;
    }
    case json::value_t::array: {
        out += '[';
        for (size_t i = 0; i < j.size(); ++i) {
            if (i)
                out += ',';
            WriteCanonical(out, j[i]);
        }
        out += ']';
        break;
    }
    case json::value_t::number_integer:
        out += std::to_string(j.get<long long>());
        break;
    case json::value_t::number_unsigned:
        out += std::to_string(j.get<unsigned long long>());
        break;
    case json::value_t::number_float:
        WriteCanonicalNumber(out, j.get<double>());
        break;
    default:
        out += j.dump();
    }
}

std::string Canonical(const json& j) {
    std::string out;
    WriteCanonical(out, j);
    return out;
}

// An expression's number: integral values become integers, as Python writes them.
json NumberJson(double x) {
    if (std::trunc(x) == x && std::fabs(x) < 9007199254740992.0)
        return static_cast<long long>(x);
    return x;
}

bool IsExpression(const json& j) {
    return j.is_string() && !j.get_ref<const std::string&>().empty() && j.get_ref<const std::string&>()[0] == '=';
}

bool HasExpressions(const json& j) {
    if (IsExpression(j))
        return true;
    if (j.is_object()) {
        for (const auto& [key, value] : j.items())
            if (key == "args" || HasExpressions(value))
                return true;
    } else if (j.is_array()) {
        for (const auto& value : j)
            if (HasExpressions(value))
                return true;
    }
    return false;
}

// ------------------------------------------------------------------ Luau <-> JSON

void PushJson(lua_State* L, const json& j) {
    switch (j.type()) {
    case json::value_t::null:
        lua_pushnil(L);
        break;
    case json::value_t::boolean:
        lua_pushboolean(L, j.get<bool>());
        break;
    case json::value_t::number_integer:
    case json::value_t::number_unsigned:
    case json::value_t::number_float:
        lua_pushnumber(L, j.get<double>());
        break;
    case json::value_t::string:
        lua_pushlstring(L, j.get_ref<const std::string&>().data(), j.get_ref<const std::string&>().size());
        break;
    case json::value_t::array:
        lua_createtable(L, static_cast<int>(j.size()), 0);
        for (size_t i = 0; i < j.size(); ++i) {
            PushJson(L, j[i]);
            lua_rawseti(L, -2, static_cast<int>(i + 1));
        }
        break;
    case json::value_t::object:
        lua_createtable(L, 0, static_cast<int>(j.size()));
        for (const auto& [key, value] : j.items()) {
            PushJson(L, value);
            lua_setfield(L, -2, key.c_str());
        }
        break;
    default:
        lua_pushnil(L);
    }
}

// Tables with keys 1..n are arrays (an empty table too); string keys make an object.
bool ToJson(lua_State* L, int index, json& out, std::string& error, int depth = 0) {
    index = lua_absindex(L, index);
    switch (lua_type(L, index)) {
    case LUA_TNIL:
        out = nullptr;
        return true;
    case LUA_TBOOLEAN:
        out = lua_toboolean(L, index) != 0;
        return true;
    case LUA_TNUMBER: {
        const double x = lua_tonumber(L, index);
        if (!std::isfinite(x)) {
            error = std::format("value is not finite ({})", x);
            return false;
        }
        out = NumberJson(x);
        return true;
    }
    case LUA_TSTRING: {
        size_t length = 0;
        const char* s = lua_tolstring(L, index, &length);
        out = std::string(s, length);
        return true;
    }
    case LUA_TTABLE: {
        if (depth > 64) {
            error = "table nests too deeply (a cycle?)";
            return false;
        }
        const int n = lua_objlen(L, index);
        int count = 0;
        bool stringKeys = false, otherKeys = false;
        lua_pushnil(L);
        while (lua_next(L, index)) {
            ++count;
            if (lua_type(L, -2) == LUA_TSTRING)
                stringKeys = true;
            else
                otherKeys = true;
            lua_pop(L, 1);
        }
        if (count == n && !stringKeys) {
            out = json::array();
            for (int i = 1; i <= n; ++i) {
                lua_rawgeti(L, index, i);
                json element;
                const bool ok = ToJson(L, -1, element, error, depth + 1);
                lua_pop(L, 1);
                if (!ok) {
                    error = std::format("[{}] {}", i, error);
                    return false;
                }
                out.push_back(std::move(element));
            }
            return true;
        }
        if (otherKeys) {
            error = "a table must be an array (keys 1..n) or have only string keys";
            return false;
        }
        out = json::object();
        lua_pushnil(L);
        while (lua_next(L, index)) {
            const std::string key = lua_tostring(L, -2);
            json element;
            if (!ToJson(L, -1, element, error, depth + 1)) {
                lua_pop(L, 2);
                error = std::format(".{} {}", key, error);
                return false;
            }
            out[key] = std::move(element);
            lua_pop(L, 1);
        }
        return true;
    }
    default:
        error = std::format("a {} has no JSON form", luaL_typename(L, index));
        return false;
    }
}

// ------------------------------------------------------------------ the py library
// Python's semantics where Luau's differ, for a line-by-line port of the layout scripts.

// round(x[, n]): to n decimals, halves to even on the exact binary value, as
// CPython does (it rounds through a correctly rounded decimal string; glibc's
// printf is correctly rounded too).
int PyRound(lua_State* L) {
    const double x = luaL_checknumber(L, 1);
    const int digits = static_cast<int>(luaL_optinteger(L, 2, 0));
    if (!std::isfinite(x)) {
        lua_pushnumber(L, x);
        return 1;
    }
    if (digits < 0) {
        const double scale = std::pow(10.0, -digits);
        lua_pushnumber(L, std::nearbyint(x / scale) * scale);
        return 1;
    }
    char buffer[400];
    std::snprintf(buffer, sizeof buffer, "%.*f", digits, x);
    lua_pushnumber(L, std::strtod(buffer, nullptr));
    return 1;
}

// sum(t): CPython 3.12's compensated (Neumaier) float sum.
int PySum(lua_State* L) {
    luaL_checktype(L, 1, LUA_TTABLE);
    const int n = lua_objlen(L, 1);
    double sum = luaL_optnumber(L, 2, 0.0), c = 0.0;
    for (int i = 1; i <= n; ++i) {
        lua_rawgeti(L, 1, i);
        const double x = luaL_checknumber(L, -1);
        lua_pop(L, 1);
        const double t = sum + x;
        c += std::fabs(sum) >= std::fabs(x) ? (sum - t) + x : (x - t) + sum;
        sum = t;
    }
    if (c != 0.0 && std::isfinite(c))
        sum += c;
    lua_pushnumber(L, sum);
    return 1;
}

double Hypot(const std::vector<double>& v) {
    if (v.size() == 2)
        return std::hypot(v[0], v[1]);
    if (v.size() == 3)
        return std::hypot(v[0], v[1], v[2]);
    long double s = 0;
    for (double x : v)
        s += static_cast<long double>(x) * x;
    return static_cast<double>(std::sqrt(s));
}

int PyHypot(lua_State* L) {
    std::vector<double> v;
    for (int i = 1, n = lua_gettop(L); i <= n; ++i)
        v.push_back(luaL_checknumber(L, i));
    lua_pushnumber(L, Hypot(v));
    return 1;
}

// dist(a, b): math.dist over two equal-length arrays.
int PyDist(lua_State* L) {
    luaL_checktype(L, 1, LUA_TTABLE);
    luaL_checktype(L, 2, LUA_TTABLE);
    const int n = lua_objlen(L, 1);
    if (lua_objlen(L, 2) != n)
        luaL_error(L, "dist: points of different dimension");
    std::vector<double> v;
    for (int i = 1; i <= n; ++i) {
        lua_rawgeti(L, 1, i);
        lua_rawgeti(L, 2, i);
        v.push_back(luaL_checknumber(L, -2) - luaL_checknumber(L, -1));
        lua_pop(L, 2);
    }
    lua_pushnumber(L, Hypot(v));
    return 1;
}

constexpr double kPi = 3.14159265358979323846;
int PyRadians(lua_State* L) {
    lua_pushnumber(L, luaL_checknumber(L, 1) * (kPi / 180.0));
    return 1;
}
int PyDegrees(lua_State* L) {
    lua_pushnumber(L, luaL_checknumber(L, 1) * (180.0 / kPi));
    return 1;
}

// a % b and a // b for floats, as CPython's float_rem / float_floor_div compute them.
void PyDivmod(double vx, double wx, double& div, double& mod) {
    mod = std::fmod(vx, wx);
    div = (vx - mod) / wx;
    if (mod != 0.0) {
        if ((wx < 0) != (mod < 0)) {
            mod += wx;
            div -= 1.0;
        }
    } else {
        mod = std::copysign(0.0, wx);
    }
    if (div != 0.0) {
        double floordiv = std::floor(div);
        if (div - floordiv > 0.5)
            floordiv += 1.0;
        div = floordiv;
    } else {
        div = std::copysign(0.0, vx / wx);
    }
}
int PyMod(lua_State* L) {
    const double b = luaL_checknumber(L, 2);
    if (b == 0.0)
        luaL_error(L, "py.mod: modulo by zero");
    double div, mod;
    PyDivmod(luaL_checknumber(L, 1), b, div, mod);
    lua_pushnumber(L, mod);
    return 1;
}
int PyFloorDiv(lua_State* L) {
    const double b = luaL_checknumber(L, 2);
    if (b == 0.0)
        luaL_error(L, "py.floordiv: division by zero");
    double div, mod;
    PyDivmod(luaL_checknumber(L, 1), b, div, mod);
    lua_pushnumber(L, div);
    return 1;
}

const luaL_Reg kPyLibrary[] = {
    {"round", PyRound},     {"sum", PySum},   {"hypot", PyHypot},           {"dist", PyDist},
    {"radians", PyRadians}, {"degrees", PyDegrees}, {"mod", PyMod}, {"floordiv", PyFloorDiv},
    {nullptr, nullptr},
};

// ------------------------------------------------------------------ the prelude
// Holds the design's state on the Luau side: the literal parameters, the module's
// definitions, the memo of evaluated values and which values each one read.

constexpr const char* kPrelude = R"LUAU(
local P = {}
local G = _G
local params, defs, poses, inverses = {}, {}, {}, {}
local memo, deps, evaluating, stack = {}, {}, {}, {}
local ctx

local function freeze(v)
    if type(v) == "table" and not table.isfrozen(v) then
        for _, x in pairs(v) do freeze(x) end
        table.freeze(v)
    end
    return v
end

local function has(name)
    return params[name] ~= nil or defs[name] ~= nil
end

local function get(name)
    local top = stack[#stack]
    if top then deps[top][name] = true end
    local p = params[name]
    if p ~= nil then return p end
    local m = memo[name]
    if m ~= nil then return m end
    local f = defs[name]
    if f == nil then error("unknown design value '" .. tostring(name) .. "'", 0) end
    if type(f) ~= "function" then
        memo[name] = freeze(f)
        return f
    end
    if evaluating[name] then error("'" .. name .. "' depends on itself", 0) end
    evaluating[name] = true
    deps[name] = {}
    table.insert(stack, name)
    local ok, r = pcall(f, ctx)
    table.remove(stack)
    evaluating[name] = nil
    if not ok then error(name .. ": " .. tostring(r), 0) end
    if r == nil then error(name .. " returned nil", 0) end
    memo[name] = freeze(r)
    return r
end

-- Runs f with its reads recorded under key (a pose: not memoised, as it takes an index).
local function tracked(key, f, ...)
    deps[key] = {}
    table.insert(stack, key)
    local ok, r = pcall(f, ...)
    table.remove(stack)
    if not ok then error(r, 0) end
    return r
end

ctx = setmetatable({}, {
    __index = function(_, k) return get(k) end,
    __newindex = function(_, k) error("design value '" .. tostring(k) .. "' is read-only", 0) end,
})

function P.setParam(name, value) params[name] = freeze(value) end
function P.get(name) return get(name) end
-- A definition may return a function (a curve such as r(h)) for others to call:
-- it has a value but no JSON form.
function P.isFunction(name) return type(get(name)) == "function" end

function P.setModule(D)
    if type(D) ~= "table" then error("a design module must return a table", 0) end
    local d, ps, inv = {}, {}, {}
    for k, v in pairs(D) do
        if k == "poses" then ps = v
        elseif k == "inverses" then inv = v
        elseif type(k) == "string" then d[k] = v end
    end
    defs, poses, inverses = d, ps, inv
    memo, deps, evaluating, stack = {}, {}, {}, {}
end

local function sortedKeys(t)
    local out = {}
    for k in pairs(t) do table.insert(out, k) end
    table.sort(out)
    return out
end
function P.definitions() return sortedKeys(defs) end
function P.shadowed()
    local out = {}
    for k in pairs(params) do
        if defs[k] ~= nil then table.insert(out, k) end
    end
    table.sort(out)
    return out
end
function P.poseNames() return sortedKeys(poses) end
function P.names()
    local all = {}
    for k in pairs(params) do all[k] = true end
    for k in pairs(defs) do all[k] = true end
    return sortedKeys(all)
end

function P.dependents(names)
    local rev = {}
    for d, reads in pairs(deps) do
        for r in pairs(reads) do
            rev[r] = rev[r] or {}
            rev[r][d] = true
        end
    end
    local out, queue, i = {}, {}, 1
    for _, n in ipairs(names) do
        if not out[n] then out[n] = true; table.insert(queue, n) end
    end
    while i <= #queue do
        local ds = rev[queue[i]]
        i += 1
        if ds then
            for d in pairs(ds) do
                if not out[d] then out[d] = true; table.insert(queue, d) end
            end
        end
    end
    return sortedKeys(out)
end

function P.invalidate(names)
    for _, n in ipairs(P.dependents(names)) do
        memo[n] = nil
        deps[n] = nil
    end
end

function P.pose(name, index)
    local f = poses[name]
    if type(f) ~= "function" then error("no pose '" .. tostring(name) .. "'", 0) end
    local r = tracked("@pose:" .. name, f, ctx, index)
    if r == nil then error("pose '" .. name .. "' returned nil", 0) end
    return r
end

function P.inverse(name, pose, index)
    local f = inverses[name]
    if type(f) ~= "function" then error("no inverse for '" .. tostring(name) .. "'", 0) end
    local r = f(ctx, pose, index)
    if type(r) ~= "table" then error("inverse '" .. name .. "' must return a table of parameters", 0) end
    return r
end

function P.moduleEnv()
    return setmetatable({}, { __index = G })
end

-- An expression's names: the language's own globals, then each table of
-- `before` in turn (instance args, innermost first, then the entity's args),
-- then the design, then `after` (the graph's parameter defaults).
function P.env(before, after, reads)
    return setmetatable({}, {
        __index = function(_, k)
            local g = G[k]
            if g ~= nil then return g end
            for i = 1, #before do
                local v = before[i][k]
                if v ~= nil then return v end
            end
            if has(k) then
                reads[k] = true
                return get(k)
            end
            local v = after[k]
            if v ~= nil then return v end
            error("unknown name '" .. tostring(k) .. "'", 0)
        end,
        __newindex = function(_, k) error("an expression cannot assign '" .. tostring(k) .. "'", 0) end,
    })
end

return P
)LUAU";

} // namespace

// ------------------------------------------------------------------ SHA-256

std::string Sha256Hex(std::string_view bytes) {
    static const uint32_t k[64] = {
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
        0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
        0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
        0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
        0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
        0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
        0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
        0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};
    uint32_t h[8] = {0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
    auto rotr = [](uint32_t x, int n) { return (x >> n) | (x << (32 - n)); };

    std::string data(bytes);
    const uint64_t bitLength = static_cast<uint64_t>(bytes.size()) * 8;
    data += static_cast<char>(0x80);
    while (data.size() % 64 != 56)
        data += '\0';
    for (int i = 7; i >= 0; --i)
        data += static_cast<char>((bitLength >> (8 * i)) & 0xff);

    for (size_t chunk = 0; chunk < data.size(); chunk += 64) {
        uint32_t w[64];
        for (int i = 0; i < 16; ++i) {
            const auto* p = reinterpret_cast<const unsigned char*>(data.data() + chunk + 4 * i);
            w[i] = (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | p[3];
        }
        for (int i = 16; i < 64; ++i) {
            const uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
            const uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16] + s0 + w[i - 7] + s1;
        }
        uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], hh = h[7];
        for (int i = 0; i < 64; ++i) {
            const uint32_t t1 = hh + (rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25)) + ((e & f) ^ (~e & g)) + k[i] + w[i];
            const uint32_t t2 = (rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22)) + ((a & b) ^ (a & c) ^ (b & c));
            hh = g;
            g = f;
            f = e;
            e = d + t1;
            d = c;
            c = b;
            b = a;
            a = t1 + t2;
        }
        h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
    }
    std::string hex;
    for (uint32_t v : h)
        hex += std::format("{:08x}", v);
    return hex;
}

std::string CanonicalJson(std::string_view text) {
    try {
        return Canonical(json::parse(text));
    } catch (const std::exception&) {
        return {};
    }
}

bool GraphHasExpressions(std::string_view graphJson) {
    try {
        const json graph = json::parse(graphJson);
        return graph.contains("parameters") || HasExpressions(graph);
    } catch (const std::exception&) {
        return false;
    }
}

// ------------------------------------------------------------------ Design

struct Design::Impl {
    lua_State* L = nullptr;
    int prelude = LUA_NOREF;
    // require: the main module's folder, every file read (the module first),
    // the modules required (path -> value) and those being run (a cycle guard)
    std::filesystem::path baseDir;
    std::vector<std::filesystem::path> files;
    int requireCache = LUA_NOREF;
    std::set<std::string> requiring;
    json params = json::object();
    long long budget = 200'000'000;
    long long spent = 0;
    std::unordered_map<std::string, std::string> bytecode; // expression -> compiled

    ~Impl() {
        if (L)
            lua_close(L);
    }

    static void Interrupt(lua_State* L, int gc) {
        if (gc >= 0)
            return;
        auto* self = static_cast<Impl*>(lua_callbacks(L)->userdata);
        if (self->budget > 0 && ++self->spent > self->budget)
            luaL_error(L, "instruction budget exhausted (a solver that does not converge?)");
    }

    // require(name) in a module: another module, relative to the requiring one's
    // folder (".luau" added when name has no extension), run once per load of
    // the main module in its own module environment; its value (true if it
    // returns nothing) is what every require of it returns. Read-only: the
    // module gets no file access of its own.
    static int Require(lua_State* L) {
        auto* self = static_cast<Impl*>(lua_callbacks(L)->userdata);
        const char* name = luaL_checkstring(L, 1);
        std::filesystem::path p = std::filesystem::path(lua_tostring(L, lua_upvalueindex(1))) / name;
        if (!p.has_extension())
            p += ".luau";
        std::error_code ec;
        const std::filesystem::path canon = std::filesystem::weakly_canonical(p, ec);
        const std::string key = (ec ? p : canon).lexically_normal().string();
        lua_getref(L, self->requireCache);
        const int cache = lua_gettop(L);
        lua_getfield(L, cache, key.c_str());
        if (!lua_isnil(L, -1))
            return 1;
        lua_pop(L, 1);
        if (self->requiring.count(key))
            luaL_error(L, "require: %s requires itself (a cycle)", key.c_str());
        std::ifstream file(key, std::ios::binary);
        if (!file)
            luaL_error(L, "require: cannot open %s", key.c_str());
        std::stringstream text;
        text << file.rdbuf();
        const std::string source = text.str();
        self->pushPrelude("moduleEnv");
        lua_call(L, 0, 1);
        lua_pushstring(L, std::filesystem::path(key).parent_path().string().c_str());
        lua_pushcclosure(L, Require, "require", 1);
        lua_setfield(L, -2, "require");
        size_t size = 0;
        char* code = luau_compile(source.data(), source.size(), nullptr, &size);
        const std::string chunk = "@" + std::filesystem::path(key).filename().string();
        const int status = luau_load(L, chunk.c_str(), code, size, -1);
        std::free(code);
        if (status != 0)
            lua_error(L);
        lua_remove(L, -2); // the env: the chunk holds it
        struct Guard {
            Impl* self;
            std::string key;
            ~Guard() { self->requiring.erase(key); }
        } guard{self, key};
        self->requiring.insert(key);
        lua_call(L, 0, 1);
        if (lua_isnil(L, -1)) {
            lua_pop(L, 1);
            lua_pushboolean(L, 1);
        }
        lua_pushvalue(L, -1);
        lua_setfield(L, cache, key.c_str());
        self->files.push_back(key);
        return 1;
    }

    bool init(std::string& error) {
        L = luaL_newstate();
        if (!L) {
            error = "could not create a Luau state";
            return false;
        }
        lua_callbacks(L)->userdata = this;
        lua_callbacks(L)->interrupt = Interrupt;
        luaL_openlibs(L);
        for (const char* name : {"os", "debug", "loadstring", "getfenv", "setfenv", "newproxy", "collectgarbage"}) {
            lua_pushnil(L);
            lua_setglobal(L, name);
        }
        luaL_register(L, "py", kPyLibrary);
        lua_pop(L, 1);
        luaL_sandbox(L); // the globals and libraries become read-only
        if (!load(kPrelude, "=csg_design_prelude", 0, error) || !call(0, 1, error))
            return false;
        prelude = lua_ref(L, -1);
        lua_pop(L, 1);
        lua_newtable(L);
        requireCache = lua_ref(L, -1);
        lua_pop(L, 1);
        return true;
    }

    // Compiles and loads a chunk; env is a stack index or 0 for the globals.
    bool load(std::string_view source, const std::string& chunkName, int env, std::string& error) {
        size_t size = 0;
        char* code = luau_compile(source.data(), source.size(), nullptr, &size);
        const int status = luau_load(L, chunkName.c_str(), code, size, env);
        std::free(code);
        if (status != 0) {
            error = lua_tostring(L, -1);
            lua_pop(L, 1);
            return false;
        }
        return true;
    }

    bool loadExpression(const std::string& expression, const std::string& chunkName, int env, std::string& error) {
        auto it = bytecode.find(expression);
        if (it == bytecode.end()) {
            const std::string source = "return " + expression;
            size_t size = 0;
            char* code = luau_compile(source.data(), source.size(), nullptr, &size);
            it = bytecode.emplace(expression, std::string(code, size)).first;
            std::free(code);
        }
        if (luau_load(L, chunkName.c_str(), it->second.data(), it->second.size(), env) != 0) {
            error = lua_tostring(L, -1);
            lua_pop(L, 1);
            return false;
        }
        return true;
    }

    // pcall with the budget reset. Leaves nresults on the stack on success.
    bool call(int nargs, int nresults, std::string& error) {
        spent = 0;
        if (lua_pcall(L, nargs, nresults, 0) != 0) {
            error = lua_isstring(L, -1) ? lua_tostring(L, -1) : "error object is not a string";
            lua_pop(L, 1);
            return false;
        }
        return true;
    }

    void pushPrelude(const char* function) {
        lua_getref(L, prelude);
        lua_getfield(L, -1, function);
        lua_remove(L, -2);
    }

    std::vector<std::string> stringList(int index) {
        std::vector<std::string> out;
        const int n = lua_objlen(L, index);
        for (int i = 1; i <= n; ++i) {
            lua_rawgeti(L, index, i);
            out.emplace_back(lua_tostring(L, -1));
            lua_pop(L, 1);
        }
        return out;
    }

    void pushStringList(const std::vector<std::string>& names) {
        lua_createtable(L, static_cast<int>(names.size()), 0);
        for (size_t i = 0; i < names.size(); ++i) {
            lua_pushstring(L, names[i].c_str());
            lua_rawseti(L, -2, static_cast<int>(i + 1));
        }
    }

    std::vector<std::string> listCall(const char* function) {
        const int top = lua_gettop(L);
        pushPrelude(function);
        std::string error;
        std::vector<std::string> out;
        if (call(0, 1, error))
            out = stringList(-1);
        lua_settop(L, top);
        return out;
    }

    // Calls a prelude function whose arguments are already pushed above it and
    // converts its one result.
    bool callToJson(int nargs, json& out, std::string& error) {
        if (!call(nargs, 1, error))
            return false;
        const bool ok = ToJson(L, -1, out, error);
        lua_pop(L, 1);
        return ok;
    }
};

Design::Design() : impl(std::make_unique<Impl>()) {}
Design::~Design() = default;

std::unique_ptr<Design> Design::Create() {
    std::unique_ptr<Design> design(new Design());
    std::string error;
    if (!design->impl->init(error))
        throw std::runtime_error("csg::Design: " + error); // the prelude is ours: only a broken build gets here
    return design;
}

void Design::setBudget(long long interrupts) { impl->budget = interrupts; }

bool Design::loadModule(const std::filesystem::path& path, std::string& outError) {
    std::ifstream file(path, std::ios::binary);
    if (!file) {
        outError = std::format("cannot open {}", path.string());
        return false;
    }
    std::stringstream source;
    source << file.rdbuf();
    // required modules are read again with it (one of them may be what changed)
    const auto baseDir = impl->baseDir;
    const auto files = impl->files;
    const int cache = impl->requireCache;
    std::error_code ec;
    const std::filesystem::path canon = std::filesystem::weakly_canonical(path, ec);
    impl->baseDir = (ec ? path : canon).parent_path();
    impl->files = {(ec ? path : canon).lexically_normal()};
    lua_newtable(impl->L);
    impl->requireCache = lua_ref(impl->L, -1);
    lua_pop(impl->L, 1);
    if (!loadModuleSource(source.str(), path.filename().string(), outError)) {
        lua_unref(impl->L, impl->requireCache);
        impl->baseDir = baseDir;
        impl->files = files;
        impl->requireCache = cache;
        return false;
    }
    lua_unref(impl->L, cache);
    return true;
}

const std::vector<std::filesystem::path>& Design::moduleFiles() const { return impl->files; }

bool Design::loadModuleSource(std::string_view source, std::string_view chunkName, std::string& outError) {
    lua_State* L = impl->L;
    const int top = lua_gettop(L);
    impl->pushPrelude("moduleEnv");
    bool ok = impl->call(0, 1, outError);
    if (ok) {
        lua_pushstring(L, impl->baseDir.string().c_str());
        lua_pushcclosure(L, Impl::Require, "require", 1);
        lua_setfield(L, -2, "require");
        ok = impl->load(source, "@" + std::string(chunkName), -1, outError);
    }
    if (ok)
        ok = impl->call(0, 1, outError); // the module's table
    if (ok) {
        impl->pushPrelude("setModule");
        lua_insert(L, -2);
        ok = impl->call(1, 0, outError);
    }
    lua_settop(L, top);
    return ok;
}

std::vector<std::string> Design::setParams(std::string_view patchJson, std::string& outError) {
    json patch;
    try {
        patch = json::parse(patchJson);
    } catch (const std::exception& e) {
        outError = std::format("parameters are not JSON: {}", e.what());
        return {};
    }
    if (!patch.is_object()) {
        outError = "parameters must be a JSON object";
        return {};
    }
    std::vector<std::string> changed;
    for (const auto& [name, value] : patch.items()) {
        if (HasExpressions(value)) {
            outError = std::format("parameter '{}' must be a literal (no '=' expressions)", name);
            return {};
        }
        const auto it = impl->params.find(name);
        const bool same = value.is_null() ? it == impl->params.end()
                                          : it != impl->params.end() && Canonical(*it) == Canonical(value);
        if (!same)
            changed.push_back(name);
    }
    lua_State* L = impl->L;
    const int top = lua_gettop(L);
    for (const std::string& name : changed) {
        const json& value = patch[name];
        impl->pushPrelude("setParam");
        lua_pushstring(L, name.c_str());
        PushJson(L, value);
        if (!impl->call(2, 0, outError)) {
            lua_settop(L, top);
            return {};
        }
        if (value.is_null())
            impl->params.erase(name);
        else
            impl->params[name] = value;
    }
    if (!changed.empty()) {
        impl->pushPrelude("invalidate");
        impl->pushStringList(changed);
        impl->call(1, 0, outError);
    }
    lua_settop(L, top);
    return changed;
}

std::string Design::paramsJson() const { return impl->params.dump(); }

std::string Design::value(std::string_view name, std::string& outError) {
    lua_State* L = impl->L;
    const int top = lua_gettop(L);
    impl->pushPrelude("get");
    lua_pushlstring(L, name.data(), name.size());
    json out;
    const bool ok = impl->callToJson(1, out, outError);
    lua_settop(L, top);
    return ok ? out.dump() : std::string();
}

std::string Design::valuesJson() {
    json out = json::object(), errors = json::object();
    lua_State* L = impl->L;
    for (const std::string& name : impl->listCall("names")) {
        std::string error;
        const int top = lua_gettop(L);
        impl->pushPrelude("isFunction");
        lua_pushstring(L, name.c_str());
        const bool function = impl->call(1, 1, error) && lua_toboolean(L, -1);
        lua_settop(L, top);
        if (function)
            continue;
        error.clear();
        const std::string text = value(name, error);
        if (text.empty())
            errors[name] = error;
        else
            out[name] = json::parse(text);
    }
    if (!errors.empty())
        out["__errors"] = std::move(errors);
    return out.dump();
}

std::vector<std::string> Design::definitions() const { return impl->listCall("definitions"); }
std::vector<std::string> Design::poses() const { return impl->listCall("poseNames"); }
std::vector<std::string> Design::shadowed() const { return impl->listCall("shadowed"); }

std::string Design::pose(std::string_view name, int index, std::string& outError) {
    lua_State* L = impl->L;
    const int top = lua_gettop(L);
    impl->pushPrelude("pose");
    lua_pushlstring(L, name.data(), name.size());
    lua_pushinteger(L, index);
    json out;
    const bool ok = impl->callToJson(2, out, outError);
    lua_settop(L, top);
    return ok ? out.dump() : std::string();
}

std::string Design::inverse(std::string_view name, std::string_view poseJson, int index, std::string& outError) {
    json pose;
    try {
        pose = json::parse(poseJson);
    } catch (const std::exception& e) {
        outError = std::format("pose is not JSON: {}", e.what());
        return {};
    }
    lua_State* L = impl->L;
    const int top = lua_gettop(L);
    impl->pushPrelude("inverse");
    lua_pushlstring(L, name.data(), name.size());
    PushJson(L, pose);
    lua_pushinteger(L, index);
    json out;
    const bool ok = impl->callToJson(3, out, outError);
    lua_settop(L, top);
    return ok ? out.dump() : std::string();
}

std::vector<std::string> Design::dependents(const std::vector<std::string>& names) const {
    lua_State* L = impl->L;
    const int top = lua_gettop(L);
    impl->pushPrelude("dependents");
    impl->pushStringList(names);
    std::string error;
    std::vector<std::string> out;
    if (impl->call(1, 1, error))
        out = impl->stringList(-1);
    lua_settop(L, top);
    return out;
}

// ------------------------------------------------------------------ resolving a graph

struct DesignResolver {
    Design::Impl& d;
    std::string source;
    json library;            // the input graph's library
    json defaults;           // the graph's "parameters"
    json entityArgs;         // per-entity overrides
    json outLibrary = json::object();
    std::set<std::string> resolving; // library keys being resolved (cycle guard)
    std::set<std::string> referencedWithArgs;
    std::vector<std::string> errors;
    int reads = LUA_NOREF;   // Luau table of design names read

    // A scope: the instance args in force, innermost first, and its Luau env.
    struct Scope {
        std::vector<json> overlays;
        int env = LUA_NOREF;
    };
    std::vector<std::unique_ptr<Scope>> scopes;

    lua_State* L() { return d.L; }

    Scope* makeScope(std::vector<json> overlays) {
        auto scope = std::make_unique<Scope>();
        scope->overlays = std::move(overlays);
        d.pushPrelude("env");
        lua_createtable(L(), static_cast<int>(scope->overlays.size()) + 1, 0);
        int i = 1;
        for (const json& overlay : scope->overlays) {
            PushJson(L(), overlay);
            lua_rawseti(L(), -2, i++);
        }
        PushJson(L(), entityArgs);
        lua_rawseti(L(), -2, i);
        PushJson(L(), defaults);
        lua_getref(L(), reads);
        std::string error;
        if (!d.call(3, 1, error)) {
            errors.push_back(std::format("{}: {}", source, error));
            lua_pushnil(L());
        }
        scope->env = lua_ref(L(), -1);
        lua_pop(L(), 1);
        scopes.push_back(std::move(scope));
        return scopes.back().get();
    }

    json evaluate(const std::string& expression, const Scope& scope, const std::string& pointer) {
        const int top = lua_gettop(L());
        lua_getref(L(), scope.env);
        std::string error;
        json out;
        const std::string chunk = std::format("={}{}", source, pointer);
        bool ok = !lua_isnil(L(), -1) && d.loadExpression(expression, chunk, -1, error);
        if (ok)
            ok = d.callToJson(0, out, error);
        lua_settop(L(), top);
        if (!ok) {
            errors.push_back(std::format("{}{}: '{}': {}", source, pointer, expression, error));
            return nullptr;
        }
        if (out.is_null()) {
            errors.push_back(std::format("{}{}: '{}' is nil", source, pointer, expression));
            return nullptr;
        }
        return out;
    }

    json walk(const json& node, const Scope& scope, const std::string& pointer) {
        if (IsExpression(node))
            return evaluate(node.get_ref<const std::string&>().substr(1), scope, pointer);
        if (node.is_array()) {
            json out = json::array();
            for (size_t i = 0; i < node.size(); ++i)
                out.push_back(walk(node[i], scope, std::format("{}/{}", pointer, i)));
            return out;
        }
        if (!node.is_object())
            return node;
        const bool instance = node.contains("type") && node["type"] == "Instance";
        json out = json::object();
        for (const auto& [key, value] : node.items()) {
            if (key == "type" || key == "ref")
                out[key] = value;
            else if (!(instance && key == "args"))
                out[key] = walk(value, scope, std::format("{}/{}", pointer, key));
        }
        if (instance && node.contains("ref") && node["ref"].is_string())
            out["ref"] = instantiate(node, scope, pointer);
        return out;
    }

    // Resolves the referenced library entry under the instance's args and
    // returns the key it was written under.
    std::string instantiate(const json& node, const Scope& scope, const std::string& pointer) {
        const std::string ref = node["ref"];
        std::vector<json> overlays = scope.overlays;
        if (node.contains("args")) {
            const json args = walk(node["args"], scope, pointer + "/args");
            if (!args.is_object()) {
                errors.push_back(std::format("{}{}/args: must be an object", source, pointer));
                return ref;
            }
            overlays.insert(overlays.begin(), args);
        }
        // An entry that instances itself with new args each time gets a new key
        // each time, which the cycle guard below cannot see.
        if (overlays.size() > 64) {
            errors.push_back(std::format("{}{}: Instance args nest more than 64 deep (a recursive library entry?)", source, pointer));
            return ref;
        }
        // The key names the entry under every overlay in force (inner wins), so two
        // instances with the same effective args share one entry.
        json merged = json::object();
        for (auto it = overlays.rbegin(); it != overlays.rend(); ++it)
            for (const auto& [k, v] : it->items())
                merged[k] = v;
        const std::string key = merged.empty() ? ref : std::format("{}@{}", ref, Sha256Hex(Canonical(merged)).substr(0, 12));
        if (!merged.empty())
            referencedWithArgs.insert(ref);
        if (!library.contains(ref))
            return key; // validation reports the missing ref
        if (outLibrary.contains(key) || resolving.count(key))
            return key;
        resolving.insert(key);
        Scope* inner = makeScope(std::move(overlays));
        json entry = walk(library[ref], *inner, std::format("/library/{}", ref));
        resolving.erase(key);
        outLibrary[key] = std::move(entry);
        return key;
    }
};

ResolvedGraph Design::resolveGraph(std::string_view graphJson, std::string_view sourceName, std::string_view argsJson) {
    ResolvedGraph result;
    json graph, args;
    try {
        graph = json::parse(graphJson);
        args = json::parse(argsJson.empty() ? std::string_view("{}") : argsJson);
    } catch (const std::exception& e) {
        result.errors.push_back(std::format("{}: not JSON: {}", sourceName, e.what()));
        return result;
    }
    if (!graph.is_object() || !args.is_object()) {
        result.errors.push_back(std::format("{}: the graph and its args must be JSON objects", sourceName));
        return result;
    }
    if (HasExpressions(args)) {
        result.errors.push_back(std::format("{}: args must be literal values (no '=' expressions)", sourceName));
        return result;
    }

    lua_State* L = impl->L;
    const int top = lua_gettop(L);
    DesignResolver r{*impl, std::string(sourceName)};
    r.library = graph.value("library", json::object());
    r.defaults = graph.value("parameters", json::object());
    r.entityArgs = std::move(args);
    if (!r.defaults.is_object() || HasExpressions(r.defaults)) {
        result.errors.push_back(std::format("{}: \"parameters\" must be an object of literal defaults", sourceName));
        return result;
    }
    lua_newtable(L);
    r.reads = lua_ref(L, -1);
    lua_pop(L, 1);

    DesignResolver::Scope* base = r.makeScope({});
    json out = json::object();
    for (const auto& [key, value] : graph.items()) {
        if (key == "parameters" || key == "library")
            continue;
        out[key] = r.walk(value, *base, "/" + key);
    }
    // Entries nothing instantiated keep their names (a literal graph resolves to
    // itself); one used only with args has no args-free form to write.
    for (const auto& [key, value] : r.library.items())
        if (!r.outLibrary.contains(key) && !r.referencedWithArgs.count(key))
            r.outLibrary[key] = r.walk(value, *base, "/library/" + key);
    if (!r.outLibrary.empty())
        out["library"] = std::move(r.outLibrary);

    lua_getref(L, r.reads);
    lua_pushnil(L);
    while (lua_next(L, -2)) {
        result.designReads.emplace_back(lua_tostring(L, -2));
        lua_pop(L, 1);
    }
    std::sort(result.designReads.begin(), result.designReads.end());
    for (const auto& scope : r.scopes)
        lua_unref(L, scope->env);
    lua_unref(L, r.reads);
    lua_settop(L, top);

    result.errors = std::move(r.errors);
    if (result.errors.empty()) {
        result.json = out.dump(2);
        result.sha256 = Sha256Hex(Canonical(out));
    }
    return result;
}

std::string Design::evaluate(std::string_view expression, std::string& outError) {
    const json graph = {{"operation", {{"value", "=" + std::string(expression)}}}};
    ResolvedGraph r = resolveGraph(graph.dump(), "expression");
    if (!r.ok()) {
        outError = r.errors.front();
        return {};
    }
    return json::parse(r.json)["operation"]["value"].dump();
}

ResolvedGraph ResolveGraph(std::string_view graphJson, std::string_view sourceName, std::string_view argsJson) {
    return Design::Create()->resolveGraph(graphJson, sourceName, argsJson);
}

} // namespace csg
