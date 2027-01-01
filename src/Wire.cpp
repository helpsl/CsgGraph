#include "Wire.hpp"

#include <cstring>
#include <type_traits>

namespace csg::wire {

namespace {

struct Writer {
    std::string bytes;

    template <class T> void operator()(const T& value) {
        static_assert(std::is_trivially_copyable_v<T>);
        bytes.append(reinterpret_cast<const char*>(&value), sizeof value);
    }
    void operator()(const std::string& text) {
        (*this)(uint64_t(text.size()));
        bytes += text;
    }
    template <class T> void operator()(const std::vector<T>& list) {
        (*this)(uint64_t(list.size()));
        if constexpr (std::is_trivially_copyable_v<T>)
            bytes.append(reinterpret_cast<const char*>(list.data()), list.size() * sizeof(T));
        else
            for (const T& entry : list)
                (*this)(entry);
    }
    void operator()(const MeshFace& f) { All(*this, f); }
    void operator()(const MeshEdge& e) { All(*this, e); }

    template <class Self, class F> static void All(Self& self, F& f) {
        self(f.firstIndex), self(f.indexCount);
        if constexpr (requires { f.vertexCount; })
            self(f.firstVertex), self(f.vertexCount);
        self(f.tags);
    }
};

struct Reader {
    std::string_view bytes;
    bool good = true;

    bool take(void* to, uint64_t size) {
        if (!good || size > bytes.size())
            return good = false;
        if (size)
            std::memcpy(to, bytes.data(), size);
        bytes.remove_prefix(size);
        return true;
    }
    template <class T> void operator()(T& value) {
        static_assert(std::is_trivially_copyable_v<T>);
        take(&value, sizeof value);
    }
    // (every entry has at least a byte: a wrong count can't ask for more than was sent)
    uint64_t count(size_t entry) {
        uint64_t n = 0;
        (*this)(n);
        if (n > bytes.size() / entry)
            good = false;
        return good ? n : 0;
    }
    void operator()(std::string& text) {
        text.resize(count(1));
        take(text.data(), text.size());
    }
    template <class T> void operator()(std::vector<T>& list) {
        if constexpr (std::is_trivially_copyable_v<T>) {
            list.resize(count(sizeof(T)));
            take(list.data(), list.size() * sizeof(T));
        } else {
            list.resize(count(8));
            for (T& entry : list)
                (*this)(entry);
        }
    }
    void operator()(MeshFace& f) { Writer::All(*this, f); }
    void operator()(MeshEdge& e) { Writer::All(*this, e); }
};

template <class Self, class R> void Fields(Self& self, R& r) {
    if constexpr (requires { r.graph; }) {
        self(r.graph), self(r.name), self(r.quality), self(r.memoryBytes);
    } else {
        self(r.mesh.vertices), self(r.mesh.indices), self(r.mesh.faces), self(r.mesh.faceTagNames);
        self(r.mesh.edges), self(r.mesh.edgeIndices), self(r.mesh.edgeTagNames);
        self(r.boundsMin), self(r.boundsMax), self(r.errors), self(r.evalMs);
        self(r.tube.radius), self(r.tube.degree), self(r.tube.poles), self(r.tube.lengths), self(r.tube.startX);
    }
}
template <class R> std::string Written(const R& r) {
    Writer w;
    Fields(w, r);
    return std::move(w.bytes);
}
template <class R> bool ReadAll(std::string_view bytes, R& r) {
    Reader reader{bytes};
    Fields(reader, r);
    return reader.good && reader.bytes.empty();
}

} // namespace

std::string Write(const Request& request) { return Written(request); }
std::string Write(const EvalResult& result) { return Written(result); }
bool Read(std::string_view bytes, Request& request) { return ReadAll(bytes, request); }
bool Read(std::string_view bytes, EvalResult& result) { return ReadAll(bytes, result); }

} // namespace csg::wire
