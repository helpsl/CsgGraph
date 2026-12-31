#include <CsgGraph/Schema.hpp>

#include <nlohmann/json.hpp>

using json = nlohmann::ordered_json;

namespace csg {

namespace {

using K = PropertyKind;

Property Num(std::string name) { return {.name = std::move(name), .kind = K::Number, .required = true}; }
Property Vec3(std::string name) {
    return {.name = std::move(name), .kind = K::Numbers, .required = true, .minCount = 3, .maxCount = 3};
}
Property Count() {
    return {.name = "count", .kind = K::Integer, .required = true, .minimum = 1, .limit = Property::Limit::AtLeast};
}
Property Child() { return {.name = "shape", .kind = K::Shape, .required = true}; }
Property Children(std::string name, int least = 1, std::string description = {}) {
    return {.name = std::move(name), .kind = K::Shapes, .required = true, .minCount = least,
            .description = std::move(description)};
}
Property Flag(std::string name, std::string description = {}) {
    return {.name = std::move(name), .kind = K::Bool, .defaultJson = "false", .description = std::move(description)};
}
Property Choice(std::string name, std::vector<std::string> choices, std::string defaultJson) {
    return {.name = std::move(name), .kind = K::Text, .defaultJson = std::move(defaultJson), .choices = std::move(choices)};
}
Property Outline(bool required = true) {
    return {.name = "profile", .kind = K::Rows, .required = required, .minCount = 3, .minWidth = 2, .maxWidth = 3,
            .description = "A closed 2-D outline in its own sketch plane: rows of [x, y] or [x, y, r] (all rows the "
                           "same width), where r rounds the corner at that vertex. With 'smooth', a periodic spline "
                           "passes through the points instead."};
}
Property Curves() { return {.name = "curves", .kind = K::Curves}; }
Property PathType() {
    return {.name = "pathType", .kind = K::Text, .defaultJson = "\"Linear\"", .choices = {"Linear", "Polyline", "Spline"},
            .description = "Straight segments between the points (Linear, or its other name Polyline), or a spline through them."};
}
Property Path() {
    return {.name = "pathPoints", .kind = K::Rows, .required = true, .minCount = 2, .minWidth = 3, .maxWidth = 3};
}

// Fillet and Chamfer: a size, the shape, and the edges by any of these (at least one).
Operation EdgeOperation(std::string name, std::string size) {
    return {.name = std::move(name),
            .properties = {Num(std::move(size)),
                           Child(),
                           {.name = "targetEdges", .kind = K::Texts, .minCount = 1},
                           Flag("allEdges", "Every edge of the shape (seams of closed surfaces excepted)."),
                           {.name = "edgesOfFaces", .kind = K::Texts, .minCount = 1,
                            .description = "Edges bounding faces with these tags."},
                           {.name = "edgesBetween", .kind = K::Texts, .minCount = 2, .maxCount = 2,
                            .description = "Edges shared by a face of the first tag and a face of the second."},
                           {.name = "edgesParallelTo", .kind = K::Numbers, .minCount = 3, .maxCount = 3,
                            .description = "Straight edges along this direction."},
                           {.name = "parallelToleranceDegrees", .kind = K::Number, .defaultJson = "5.0"}},
            .choices = {{{"targetEdges", "allEdges", "edgesOfFaces", "edgesBetween", "edgesParallelTo"}}}};
}

std::vector<Operation> MakeOperations() {
    const std::vector<std::string> caps = {"Lateral", "TopCap", "BottomCap"}, capEdges = {"TopCap_Edge", "BottomCap_Edge"};
    const std::vector<std::string> ends = {"Lateral", "StartCap", "EndCap"}, endEdges = {"StartCap_Edge", "EndCap_Edge"};
    return {
        {.name = "MakeBox",
         .properties = {Num("dx"), Num("dy"), Num("dz")},
         .faceTags = {"Top", "Bottom", "Left", "Right", "Front", "Back"},
         .edgeTags = {"Top_Front", "Top_Back", "Top_Left", "Top_Right", "Bottom_Front", "Bottom_Back", "Bottom_Left",
                      "Bottom_Right", "Front_Left", "Front_Right", "Back_Left", "Back_Right"}},
        {.name = "MakeCylinder", .properties = {Num("radius"), Num("height")}, .faceTags = caps, .edgeTags = capEdges},
        {.name = "MakeSphere", .properties = {Num("radius")}, .faceTags = {"Surface"}},
        {.name = "MakeCone",
         .properties = {Num("bottomRadius"), Num("topRadius"), Num("height")},
         .faceTags = caps,
         .edgeTags = capEdges},
        {.name = "MakeWedge",
         .properties = {Num("dx"), Num("dy"), Num("dz"), Num("xmin"), Num("xmax"), Num("zmin"), Num("zmax")}},
        {.name = "MakeTorus", .properties = {Num("majorRadius"), Num("minorRadius")}, .faceTags = {"Surface"}},
        {.name = "MakePipe",
         .properties = {Path(), Num("radius"), PathType()},
         .faceTags = ends,
         .edgeTags = endEdges},
        {.name = "MakePolygonPrism",
         .properties = {{.name = "points", .kind = K::Rows, .required = true, .minCount = 3, .minWidth = 2, .maxWidth = 2},
                        Num("height")}},
        {.name = "Cut", .properties = {Children("objects"), Children("tools")}},
        {.name = "Fuse",
         .properties = {Children("shapes"),
                        Flag("separate", "The shapes are meant to stay separate solids (a joint's bolts drawn apart): no "
                                         "warning that one does not touch the rest.")}},
        {.name = "Common", .properties = {Children("shapes")}},
        EdgeOperation("Fillet", "radius"),
        EdgeOperation("Chamfer", "distance"),
        {.name = "Extrude",
         .properties = {Outline(), Num("height"), Flag("smooth"), Curves()},
         .faceTags = {"Top", "Bottom", "Side"},
         .edgeTags = {"Top_Edge", "Bottom_Edge"}},
        {.name = "Revolve",
         .properties = {Outline(),
                        {.name = "angleDegrees", .kind = K::Number, .defaultJson = "360.0",
                         .description = "The profile's x is the radius (>= 0) and y the height; it turns about Z."},
                        Flag("smooth"), Curves()},
         .faceTags = {"Surface", "Start", "End"}},
        {.name = "Sweep",
         .properties = {Path(), Outline(false),
                        {.name = "radius", .kind = K::Number,
                         .description = "An exact circle as the profile, instead of 'profile': it meshes with far fewer "
                                        "triangles than a smooth profile through points.",
                         .minimum = 0, .limit = Property::Limit::Above},
                        PathType(), Flag("interpolate"),
                        Choice("trihedron", {"CorrectedFrenet", "Discrete"}, "\"CorrectedFrenet\""),
                        Choice("corners", {"Right", "Round"}, ""),
                        {.name = "bendRadius", .kind = K::Number, .defaultJson = "0.0"}, Flag("smooth"), Curves()},
         .faceTags = ends,
         .edgeTags = endEdges,
         .choices = {{{"profile", "radius"}, true}}},
        {.name = "Profile",
         .properties = {Outline(), Flag("smooth"), Curves()},
         .description = "A section of a Loft (and only that)."},
        {.name = "Loft",
         .properties = {Children("shapes", 2, "Profile sections, placed by their transforms."), Flag("ruled")},
         .faceTags = {"Lateral", "Bottom", "Top"},
         .edgeTags = {"Bottom_Edge", "Top_Edge"}},
        {.name = "MakeShell",
         .properties = {Num("thickness"), {.name = "facesToRemove", .kind = K::Texts, .required = true, .minCount = 1}, Child()}},
        {.name = "MakeOffset", .properties = {Num("offsetDistance"), Child()}},
        {.name = "Mirror", .properties = {Vec3("planeOrigin"), Vec3("planeNormal"), Child()}},
        {.name = "LinearPattern", .properties = {Count(), Vec3("stepOffset"), Child()}},
        {.name = "CircularPattern",
         .properties = {Count(), Vec3("axisOrigin"), Vec3("axisDirection"), Num("angleDegrees"), Child()}},
        {.name = "ClearTags",
         .properties = {{.name = "mode", .kind = K::Text, .required = true, .choices = {"keep", "remove"}},
                        Child(),
                        {.name = "targetFaceTags", .kind = K::Texts},
                        {.name = "targetEdgeTags", .kind = K::Texts}}},
        {.name = "Instance",
         .properties = {{.name = "ref", .kind = K::Text, .required = true, .description = "A key in the graph's library."},
                        {.name = "args", .kind = K::Args,
                         .description = "Names for the referenced library entry's expressions; each distinct set resolves "
                                        "to an entry of its own."}}},
    };
}

// A value may instead be a Luau expression, "=...".
json OrExpression(const char* type) { return {{"type", {type, "string"}}, {"pattern", "^="}}; }

json List(json items, int least, int most) {
    json out = OrExpression("array");
    out["items"] = std::move(items);
    if (least > 0) out["minItems"] = least;
    if (most > 0) out["maxItems"] = most;
    return out;
}

json KindSchema(const Property& p) {
    const json number = OrExpression("number"), text = {{"type", "string"}};
    const json operation = {{"$ref", "#/definitions/operation"}};
    switch (p.kind) {
    case K::Number: return number;
    case K::Integer: return OrExpression("integer");
    case K::Bool: return OrExpression("boolean");
    case K::Text: return p.choices.empty() ? text : json{{"type", "string"}, {"enum", p.choices}};
    case K::Numbers: return List(number, p.minCount, p.maxCount);
    case K::Rows: return List(List(number, p.minWidth, p.maxWidth), p.minCount, p.maxCount);
    case K::Texts: return List(text, p.minCount, p.maxCount);
    case K::Curves: {
        const json tangent = {{"type", "array"}, {"minItems", 2}, {"maxItems", 2}};
        return List({{"type", "object"},
                     {"required", {"from", "to"}},
                     {"properties", {{"from", {{"type", "integer"}}}, {"to", {{"type", "integer"}}},
                                     {"startTangent", tangent}, {"endTangent", tangent}}}}, p.minCount, p.maxCount);
    }
    case K::Shape: return operation;
    case K::Shapes: return List(operation, p.minCount, p.maxCount);
    case K::Transform:
        return {{"type", "object"},
                {"properties",
                 {{"translation", List(number, 3, 3)},
                  {"rotation", {{"type", "object"},
                                {"properties", {{"axis", List(number, 3, 3)}, {"angleDegrees", number}}},
                                {"additionalProperties", false}}},
                  {"scale", {{"type", {"number", "string"}}, {"pattern", "^="}, {"exclusiveMinimum", 0},
                             {"description", "Uniform, about the operation's origin, applied first."}}}}},
                {"additionalProperties", false}};
    case K::TagMap: return {{"type", "object"}, {"additionalProperties", text}};
    case K::TagRules: {
        json fields = json::object();
        for (const std::string& f : p.choices) fields[f] = text;
        return List({{"type", "object"}, {"properties", fields}, {"required", p.choices}, {"additionalProperties", false}},
                    p.minCount, p.maxCount);
    }
    case K::Args: return {{"type", "object"}};
    }
    return json::object();
}

json PropertySchema(const Property& p) {
    json out = KindSchema(p);
    if (p.limit != Property::Limit::None)
        out[p.limit == Property::Limit::Above ? "exclusiveMinimum" : "minimum"] = p.minimum;
    if (!p.defaultJson.empty()) out["default"] = json::parse(p.defaultJson);
    if (!p.description.empty()) out["description"] = p.description;
    return out;
}

} // namespace

const Property* Operation::property(std::string_view wanted) const {
    for (const Property& p : properties)
        if (p.name == wanted) return &p;
    return nullptr;
}

const std::vector<Operation>& Operations() {
    static const std::vector<Operation> all = MakeOperations();
    return all;
}

const Operation* FindOperation(std::string_view name) {
    for (const Operation& o : Operations())
        if (o.name == name) return &o;
    return nullptr;
}

const std::vector<Property>& CommonProperties() {
    static const std::vector<Property> common = {
        {.name = "transform", .kind = K::Transform},
        {.name = "faceTags", .kind = K::TagMap,
         .description = "Maps intrinsic face names or existing face tags to new face tags; 'Generated' names the faces the operation makes."},
        {.name = "edgeTags", .kind = K::TagMap,
         .description = "Maps intrinsic edge names or existing edge tags to new edge tags; 'Generated' names the edges the operation makes."},
        {.name = "intersectionEdgeTags", .kind = K::TagRules, .minCount = 1, .choices = {"touchingFaceTag", "assignEdgeTag"}},
        {.name = "intersectionFaceTags", .kind = K::TagRules, .minCount = 1, .choices = {"sourceFaceTag", "assignFaceTag"}},
    };
    return common;
}

std::string SchemaJson() {
    json names = json::array(), rules = json::array(), common = json::object();
    for (const Operation& o : Operations()) names.push_back(o.name);
    common["type"] = {{"type", "string"}, {"enum", names}};
    for (const Property& p : CommonProperties()) common[p.name] = PropertySchema(p);

    for (const Operation& o : Operations()) {
        json required = json::array(), properties = json::object(), allowed = json::array({"type"});
        for (const Property& p : CommonProperties()) allowed.push_back(p.name);
        for (const Property& p : o.properties) {
            if (p.required) required.push_back(p.name);
            properties[p.name] = PropertySchema(p);
            allowed.push_back(p.name);
        }
        for (const auto& [block, tags] : {std::pair{"faceTags", &o.faceTags}, std::pair{"edgeTags", &o.edgeTags}})
            for (const std::string& tag : *tags) properties[block]["properties"][tag] = {{"type", "string"}};
        json then = json::object();
        if (!o.description.empty()) then["description"] = o.description;
        then["required"] = required;
        for (const PropertyChoice& c : o.choices)
            for (const std::string& name : c.names)
                then[c.exactlyOne ? "oneOf" : "anyOf"].push_back({{"required", {name}}});
        then["properties"] = properties;
        then["propertyNames"] = {{"enum", allowed}};
        rules.push_back({{"if", {{"properties", {{"type", {{"const", o.name}}}}}}}, {"then", then}});
    }

    const json operation = {{"$ref", "#/definitions/operation"}};
    json out = {
        {"$id", "csg_graph.schema.json"},
        {"$schema", "http://json-schema.org/draft-07/schema#"},
        {"title", "CSG Graph Schema"},
        {"$comment", "Written by csg_schema from CsgGraph's own description (include/CsgGraph/Schema.hpp): edit that."},
        {"description",
         "Schema for the external JSON files containing Constructive Solid Geometry operations. Version 2 (Design.hpp): an "
         "optional 'parameters' block gives each name a default, any number, boolean or array may instead be a Luau "
         "expression string starting with '=', and an Instance may pass 'args'. Resolving such a graph yields a version-1 "
         "graph with literals only."},
        {"type", "object"},
        {"properties",
         {{"library", {{"type", "object"},
                       {"description", "A dictionary of reusable operations that can be referenced via the 'Instance' operation type."},
                       {"additionalProperties", operation}}},
          {"operation", operation},
          {"parameters", {{"type", "object"},
                          {"description", "Defaults for the names expressions read, so the graph evaluates on its own. A "
                                          "design's values (Design.hpp) and per-entity args override them."},
                          {"additionalProperties", {{"type", {"number", "boolean", "string", "array"}}}}}},
          {"deflection", {{"type", "array"}, {"minItems", 2}, {"maxItems", 3},
                          {"items", {{"type", "number"}, {"minimum", 0}}},
                          {"description", "The graph's own tessellation, [linear, angular, shortest edge?] as a design's "
                                          "deflection: a host builds this graph at it instead of its design's (small "
                                          "hardware in a coarse design)."}}}}},
        {"required", {"operation"}},
        {"additionalProperties", false},
        {"definitions",
         {{"operation", {{"type", "object"}, {"required", {"type"}}, {"properties", common}, {"allOf", rules}}}}}};
    return out.dump(2) + "\n";
}

} // namespace csg
