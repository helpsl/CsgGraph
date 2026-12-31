#pragma once

// What a graph can hold: every operation, its properties, their kinds, limits and
// defaults. This is the one description; the validation, schema/csg_graph.schema.json
// (csg_schema writes it) and a host's component types all come from it.
//
// A host with an entity tree makes a component type of each operation: its value
// properties are the component's, and its Shape and Shapes properties name what the
// child entities are to it (a Cut's "objects" and "tools").
//
// Needs no OpenCASCADE and names no JSON type.

#include <string>
#include <string_view>
#include <vector>

namespace csg {

enum class PropertyKind {
    Number,
    Integer,
    Bool,
    Text,
    Numbers,   // a list of numbers (a point, a direction)
    Rows,      // a list of rows of numbers (a path's points, an outline)
    Texts,     // a list of tags
    Curves,    // an outline's spline spans: [{from, to, startTangent?, endTangent?}]
    Shape,     // one operation
    Shapes,    // a list of operations
    Transform, // {translation?, rotation? {axis, angleDegrees}, scale?}
    TagMap,    // {from: to}
    TagRules,  // a list of {first field, second field}, both text (Property::choices)
    Args       // {name: value}, for an Instance's library entry
};

struct Property {
    std::string name;
    PropertyKind kind = PropertyKind::Number;
    bool required = false;
    std::string defaultJson = {};          // what leaving it out means, as JSON; empty: nothing is assumed
    int minCount = 0, maxCount = 0;        // lists: entries (maxCount 0: no limit)
    int minWidth = 0, maxWidth = 0;        // Rows: numbers in a row
    std::vector<std::string> choices = {}; // Text: the values allowed (none: any); TagRules: its two fields
    std::string description = {};
    double minimum = 0;                    // Number, Integer
    enum class Limit { None, AtLeast, Above } limit = Limit::None;
};

// Properties of which one must be given: at least one, or exactly one.
struct PropertyChoice {
    std::vector<std::string> names;
    bool exactlyOne = false;
};

struct Operation {
    std::string name;
    std::vector<Property> properties;       // its own, without CommonProperties()
    std::vector<std::string> faceTags = {}; // the names it gives its own faces and edges
    std::vector<std::string> edgeTags = {};
    std::vector<PropertyChoice> choices = {};
    std::string description = {};

    const Property* property(std::string_view name) const; // nullptr: none of its own
};

const std::vector<Operation>& Operations();
const Operation* FindOperation(std::string_view name); // nullptr: no such operation
const std::vector<Property>& CommonProperties();       // what any operation may carry

// The same as a JSON Schema (draft 7), for editors and other tools.
std::string SchemaJson();

} // namespace csg
