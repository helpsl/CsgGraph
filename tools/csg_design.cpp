// csg_design: the parametric design from the command line, without OpenCASCADE.
//
//   csg_design resolve <graph.geom.json> [--design m.luau] [--params p.json] [--args a.json] [--hash]
//       The literal graph (or with --hash only its sha256) on stdout.
//   csg_design resolve <graph.geom.json> --design m.luau --args-batch list.json
//       list.json: a JSON array of args objects. The design is loaded once and the graph resolved
//       for each; stdout is a JSON array with, per entry, the literal graph as a string (exactly
//       what the single form prints, without its newline) or null where it failed (the errors on
//       stderr, prefixed by the entry's index). For tools that resolve thousands of parts.
//   csg_design values --design m.luau [--params p.json] [name ...]
//       Every parameter and definition (or the named ones) as a JSON object.
//   csg_design pose <name> [index] --design m.luau [--params p.json]
//   csg_design pose --names-batch list.json --design m.luau [--params p.json]
//       list.json: a JSON array of pose names; stdout a JSON array of the poses (null where one
//       failed, the error on stderr prefixed by its index).
//   csg_design eval "<expression>" --design m.luau [--params p.json]
//   csg_design definitions --design m.luau
//       The module's definitions and poses, one per line (poses as "pose:<name>").
//   csg_design identity <graph.geom.json ...>
//       Checks that each literal graph resolves to itself (equal as parsed JSON).
//   csg_design diff <a.json> <b.json> [--tol 1e-6]
//       Numbers compared within tol, everything else exactly; differences on
//       stdout as JSON pointers. Exit status 1 when they differ.

#include <CsgGraph/Design.hpp>

#include <nlohmann/json.hpp>

#include <cmath>
#include <cstdio>
#include <algorithm>
#include <format>
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

using json = nlohmann::json;

namespace {

std::string ReadFile(const std::string& path) {
    std::ifstream file(path, std::ios::binary);
    if (!file) {
        std::cerr << "csg_design: cannot open " << path << "\n";
        std::exit(2);
    }
    std::stringstream s;
    s << file.rdbuf();
    return s.str();
}

struct Options {
    std::vector<std::string> positional;
    std::string design, params, args, argsBatch, namesBatch;
    bool hash = false;
    double tol = 1e-6;
};

Options Parse(int argc, char** argv) {
    Options o;
    for (int i = 2; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= argc) {
                std::cerr << "csg_design: " << a << " needs a value\n";
                std::exit(2);
            }
            return argv[++i];
        };
        if (a == "--design")
            o.design = next();
        else if (a == "--params")
            o.params = next();
        else if (a == "--args")
            o.args = next();
        else if (a == "--args-batch")
            o.argsBatch = next();
        else if (a == "--names-batch")
            o.namesBatch = next();
        else if (a == "--tol")
            o.tol = std::stod(next());
        else if (a == "--hash")
            o.hash = true;
        else
            o.positional.push_back(a);
    }
    return o;
}

std::unique_ptr<csg::Design> MakeDesign(const Options& o) {
    auto design = csg::Design::Create();
    std::string error;
    if (!o.design.empty() && !design->loadModule(o.design, error)) {
        std::cerr << "csg_design: " << error << "\n";
        std::exit(1);
    }
    if (!o.params.empty()) {
        json params = json::parse(ReadFile(o.params));
        // A scene's CsgDesign component, or a bare object of parameters.
        if (params.contains("params") && params["params"].is_object())
            params = params["params"];
        design->setParams(params.dump(), error);
        if (!error.empty()) {
            std::cerr << "csg_design: " << error << "\n";
            std::exit(1);
        }
    }
    for (const auto& name : design->shadowed())
        std::cerr << "csg_design: warning: parameter " << name << " hides the module's definition\n";
    return design;
}

void Diff(const json& a, const json& b, const std::string& at, double tol, std::vector<std::string>& out) {
    if (a.is_number() && b.is_number()) {
        const double x = a.get<double>(), y = b.get<double>();
        if (std::fabs(x - y) > tol)
            out.push_back(std::format("{}: {} != {} (by {:.3g})", at.empty() ? "/" : at, x, y, x - y));
        return;
    }
    if (a.type() != b.type()) {
        out.push_back(std::format("{}: {} != {}", at.empty() ? "/" : at, a.dump(), b.dump()));
        return;
    }
    if (a.is_array()) {
        if (a.size() != b.size())
            out.push_back(std::format("{}: {} elements != {}", at.empty() ? "/" : at, a.size(), b.size()));
        for (size_t i = 0; i < std::min(a.size(), b.size()); ++i)
            Diff(a[i], b[i], std::format("{}/{}", at, i), tol, out);
    } else if (a.is_object()) {
        for (const auto& [k, v] : a.items()) {
            if (!b.contains(k))
                out.push_back(std::format("{}/{}: only in the first", at, k));
            else
                Diff(v, b[k], std::format("{}/{}", at, k), tol, out);
        }
        for (const auto& [k, v] : b.items())
            if (!a.contains(k))
                out.push_back(std::format("{}/{}: only in the second", at, k));
    } else if (a != b) {
        out.push_back(std::format("{}: {} != {}", at.empty() ? "/" : at, a.dump(), b.dump()));
    }
}

int Usage() {
    std::cerr << "usage: csg_design resolve|values|pose|eval|definitions|identity|diff ... (see tools/csg_design.cpp)\n";
    return 2;
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 2)
        return Usage();
    const std::string command = argv[1];
    const Options o = Parse(argc, argv);

    if (command == "resolve") {
        if (o.positional.size() != 1)
            return Usage();
        auto design = MakeDesign(o);
        if (!o.argsBatch.empty()) {
            const std::string graph = ReadFile(o.positional[0]);
            const json list = json::parse(ReadFile(o.argsBatch));
            json out = json::array();
            for (size_t i = 0; i < list.size(); ++i) {
                const csg::ResolvedGraph r = design->resolveGraph(graph, o.positional[0], list[i].dump());
                for (const auto& e : r.errors)
                    std::cerr << i << ": " << e << "\n";
                if (r.ok())
                    out.push_back(o.hash ? r.sha256 : r.json);
                else
                    out.push_back(nullptr);
            }
            std::cout << out.dump() << "\n";
            return 0;
        }
        const csg::ResolvedGraph r = design->resolveGraph(ReadFile(o.positional[0]), o.positional[0],
                                                          o.args.empty() ? "{}" : ReadFile(o.args));
        for (const auto& e : r.errors)
            std::cerr << e << "\n";
        if (!r.ok())
            return 1;
        std::cout << (o.hash ? r.sha256 : r.json) << "\n";
        return 0;
    }
    if (command == "values") {
        auto design = MakeDesign(o);
        json values = json::parse(design->valuesJson());
        if (!o.positional.empty()) {
            json picked = json::object();
            for (const auto& name : o.positional) {
                std::string error;
                const std::string v = design->value(name, error);
                if (v.empty()) {
                    std::cerr << name << ": " << error << "\n";
                    return 1;
                }
                picked[name] = json::parse(v);
            }
            values = std::move(picked);
        }
        std::cout << values.dump(1) << "\n";
        return values.contains("__errors") ? 1 : 0;
    }
    if (command == "pose" && !o.namesBatch.empty()) {
        auto design = MakeDesign(o);
        const json names = json::parse(ReadFile(o.namesBatch));
        json out = json::array();
        for (size_t i = 0; i < names.size(); ++i) {
            std::string error;
            const std::string p = design->pose(names[i].get<std::string>(), 0, error);
            if (p.empty()) {
                std::cerr << i << ": " << error << "\n";
                out.push_back(nullptr);
            } else {
                out.push_back(json::parse(p));
            }
        }
        std::cout << out.dump() << "\n";
        return 0;
    }
    if (command == "pose") {
        if (o.positional.empty())
            return Usage();
        auto design = MakeDesign(o);
        std::string error;
        const std::string p = design->pose(o.positional[0], o.positional.size() > 1 ? std::stoi(o.positional[1]) : 0, error);
        if (p.empty()) {
            std::cerr << error << "\n";
            return 1;
        }
        std::cout << json::parse(p).dump(1) << "\n";
        return 0;
    }
    if (command == "eval") {
        if (o.positional.size() != 1)
            return Usage();
        auto design = MakeDesign(o);
        std::string error;
        const std::string v = design->evaluate(o.positional[0], error);
        if (v.empty()) {
            std::cerr << error << "\n";
            return 1;
        }
        std::cout << v << "\n";
        return 0;
    }
    if (command == "definitions") {
        auto design = MakeDesign(o);
        for (const auto& name : design->definitions())
            std::cout << name << "\n";
        for (const auto& name : design->poses())
            std::cout << "pose:" << name << "\n";
        return 0;
    }
    if (command == "identity") {
        int failed = 0;
        auto design = csg::Design::Create();
        for (const auto& path : o.positional) {
            const std::string text = ReadFile(path);
            const csg::ResolvedGraph r = design->resolveGraph(text, path);
            if (!r.ok()) {
                ++failed;
                for (const auto& e : r.errors)
                    std::cout << e << "\n";
            } else if (json::parse(r.json) != json::parse(text)) {
                // Exact, number types included: the parser then sees the same document.
                ++failed;
                std::cout << path << ": resolves to a different graph\n";
            }
        }
        std::cout << std::format("{} of {} graphs resolve to themselves\n", o.positional.size() - failed, o.positional.size());
        return failed ? 1 : 0;
    }
    if (command == "diff") {
        if (o.positional.size() != 2)
            return Usage();
        std::vector<std::string> out;
        Diff(json::parse(ReadFile(o.positional[0])), json::parse(ReadFile(o.positional[1])), "", o.tol, out);
        for (const auto& line : out)
            std::cout << line << "\n";
        std::cerr << std::format("{} difference(s) at tol {}\n", out.size(), o.tol);
        return out.empty() ? 0 : 1;
    }
    return Usage();
}
