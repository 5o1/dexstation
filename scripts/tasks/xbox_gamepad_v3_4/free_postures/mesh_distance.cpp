// Double-precision triangle geometry for the offline posture verifier.
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

namespace {

using Vec = std::array<double, 3>;
using Triangle = std::array<Vec, 3>;

Vec operator+(const Vec& a, const Vec& b) {
    return {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
}

Vec operator-(const Vec& a, const Vec& b) {
    return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}

Vec operator*(double scale, const Vec& a) {
    return {scale * a[0], scale * a[1], scale * a[2]};
}

double dot(const Vec& a, const Vec& b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

Vec cross(const Vec& a, const Vec& b) {
    return {a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0]};
}

double norm2(const Vec& a) {
    return dot(a, a);
}

double clamped(double t) {
    return std::clamp(t, 0.0, 1.0);
}

Vec project_segment(const Vec& p, const Vec& a, const Vec& b) {
    const Vec v = b - a;
    const double length = norm2(v);
    return length > 0 ? a + clamped(dot(p - a, v) / length) * v : a;
}

Vec project_triangle(const Vec& p, const Triangle& t) {
    const Vec u = t[1] - t[0];
    const Vec v = t[2] - t[0];
    const Vec normal = cross(u, v);
    const double area2 = norm2(normal);
    if (area2 > 0) {
        const double a = dot(cross(p - t[0], v), normal) / area2;
        const double b = dot(cross(u, p - t[0]), normal) / area2;
        if (a >= 0 && b >= 0 && a + b <= 1) {
            return t[0] + a * u + b * v;
        }
    }
    Vec best = t[0];
    for (int i = 0; i < 3; ++i) {
        const Vec q = project_segment(p, t[i], t[(i + 1) % 3]);
        if (norm2(p - q) < norm2(p - best)) {
            best = q;
        }
    }
    return best;
}

double segment_distance2(const Vec& a, const Vec& b, const Vec& c, const Vec& d) {
    const Vec u = b - a;
    const Vec v = d - c;
    const Vec delta = c - a;
    const Vec n = cross(u, v);
    const double denom = norm2(n);
    if (denom > 0) {
        const double t = dot(cross(delta, v), n) / denom;
        const double s = dot(cross(delta, u), n) / denom;
        if (t >= 0 && t <= 1 && s >= 0 && s <= 1) {
            return norm2(a + t * u - c - s * v);
        }
    }
    return std::min({norm2(a - project_segment(a, c, d)),
                     norm2(b - project_segment(b, c, d)),
                     norm2(c - project_segment(c, a, b)),
                     norm2(d - project_segment(d, a, b))});
}

// Transverse intersection parameter. Coplanar features are handled by
// the distance queries over triangle vertices and edges.
bool edge_hit(const Vec& a, const Vec& b, const Triangle& t, double& s) {
    const Vec u = t[1] - t[0];
    const Vec v = t[2] - t[0];
    const Vec normal = cross(u, v);
    const double denom = dot(normal, b - a);
    if (denom == 0) {
        return false;
    }
    s = dot(normal, t[0] - a) / denom;
    if (s < 0 || s > 1) {
        return false;
    }
    const Vec p = a + s * (b - a) - t[0];
    const double area2 = norm2(normal);
    const double x = dot(cross(p, v), normal) / area2;
    const double y = dot(cross(u, p), normal) / area2;
    return x >= 0 && y >= 0 && x + y <= 1;
}

double triangle_distance2(const Triangle& a, const Triangle& b) {
    double best = std::numeric_limits<double>::infinity();
    for (int i = 0; i < 3; ++i) {
        const int next = (i + 1) % 3;
        double s;
        if (edge_hit(a[i], a[next], b, s) || edge_hit(b[i], b[next], a, s)) {
            return 0.0;
        }
        best = std::min({best, norm2(a[i] - project_triangle(a[i], b)),
                        norm2(b[i] - project_triangle(b[i], a))});
        for (int j = 0; j < 3; ++j) {
            best = std::min(best, segment_distance2(a[i], a[next], b[j], b[(j + 1) % 3]));
        }
    }
    return best;
}

constexpr double infinity = std::numeric_limits<double>::infinity();

struct Box {
    Vec low{infinity, infinity, infinity};
    Vec high{-infinity, -infinity, -infinity};

    void add(const Vec& p) {
        for (int i = 0; i < 3; ++i) {
            low[i] = std::min(low[i], p[i]);
            high[i] = std::max(high[i], p[i]);
        }
    }

    bool contains(const Vec& p) const {
        for (int i = 0; i < 3; ++i) {
            if (p[i] < low[i] || p[i] > high[i]) {
                return false;
            }
        }
        return true;
    }

    double distance2(const Box& other) const {
        double result = 0;
        for (int i = 0; i < 3; ++i) {
            const double sep = std::max({0.0, low[i] - other.high[i], other.low[i] - high[i]});
            result += sep * sep;
        }
        return result;
    }

    double span() const {
        return norm2(high - low);
    }
};

struct Node {
    Box box;
    int begin;
    int end;
    int left = -1;
    int right = -1;

    bool leaf() const {
        return left == -1;
    }
};

struct Mesh {
    std::vector<Triangle> faces;
    std::vector<Node> nodes;
    std::vector<Vec> vertices;

    Mesh(const double* v, int count) {
        faces.reserve(count);
        vertices.reserve(3 * count);
        for (int i = 0; i < count; ++i) {
            Triangle triangle;
            for (Vec& p : triangle) {
                p = {*v, *(v + 1), *(v + 2)};
                v += 3;
                vertices.push_back(p);
            }
            faces.push_back(triangle);
        }
        std::sort(vertices.begin(), vertices.end());
        vertices.erase(std::unique(vertices.begin(), vertices.end()), vertices.end());
        build(0, count);
    }

    int build(int begin, int end) {
        Box box;
        for (int i = begin; i < end; ++i) {
            for (const Vec& v : faces[i]) {
                box.add(v);
            }
        }
        const int index = static_cast<int>(nodes.size());
        nodes.push_back(Node{box, begin, end});
        if (end - begin <= 4) {
            return index;
        }
        const Vec spans = box.high - box.low;
        const int axis = static_cast<int>(std::max_element(spans.begin(), spans.end()) - spans.begin());
        const int mid = (begin + end) / 2;
        const auto centroid = [axis](const Triangle& t) {
            return t[0][axis] + t[1][axis] + t[2][axis];
        };
        std::nth_element(faces.begin() + begin, faces.begin() + mid, faces.begin() + end,
                         [&](const Triangle& a, const Triangle& b) { return centroid(a) < centroid(b); });
        const int left = build(begin, mid);
        const int right = build(mid, end);
        nodes[index].left = left;
        nodes[index].right = right;
        return index;
    }

    bool inside(const Vec& p) const {
        if (!nodes[0].box.contains(p)) {
            return false;
        }
        double angles = 0.0;
        for (const Triangle& t : faces) {
            const Vec a = t[0] - p;
            const Vec b = t[1] - p;
            const Vec c = t[2] - p;
            const double la = std::sqrt(norm2(a)), lb = std::sqrt(norm2(b)), lc = std::sqrt(norm2(c));
            angles += std::atan2(dot(a, cross(b, c)), la * lb * lc + dot(a, b) * lc +
                                 dot(b, c) * la + dot(c, a) * lb);
        }
        return std::abs(angles) > 3.14159265358979323846;
    }

    void nearest(const Vec& p, const Box& point, int i, double& best) const {
        const Node& node = nodes[i];
        if (node.box.distance2(point) >= best) {
            return;
        }
        if (node.leaf()) {
            for (int j = node.begin; j < node.end; ++j) {
                best = std::min(best, norm2(p - project_triangle(p, faces[j])));
            }
            return;
        }
        int a = node.left, b = node.right;
        if (nodes[b].box.distance2(point) < nodes[a].box.distance2(point)) {
            std::swap(a, b);
        }
        nearest(p, point, a, best);
        nearest(p, point, b, best);
    }

    double point_distance2(const Vec& p) const {
        double best = infinity;
        nearest(p, Box{p, p}, 0, best);
        return best;
    }
};

void nearest_pair(const Mesh& a, const Mesh& b, int i, int j, double& best) {
    const Node& na = a.nodes[i];
    const Node& nb = b.nodes[j];
    if (na.box.distance2(nb.box) >= best) {
        return;
    }
    if (na.leaf() && nb.leaf()) {
        for (int u = na.begin; u < na.end; ++u) {
            for (int v = nb.begin; v < nb.end; ++v) {
                best = std::min(best, triangle_distance2(a.faces[u], b.faces[v]));
            }
        }
        return;
    }
    if (nb.leaf() || (!na.leaf() && na.box.span() >= nb.box.span())) {
        int first = na.left, second = na.right;
        if (a.nodes[second].box.distance2(nb.box) < a.nodes[first].box.distance2(nb.box)) {
            std::swap(first, second);
        }
        nearest_pair(a, b, first, j, best);
        nearest_pair(a, b, second, j, best);
    } else {
        int first = nb.left, second = nb.right;
        if (b.nodes[second].box.distance2(na.box) < b.nodes[first].box.distance2(na.box)) {
            std::swap(first, second);
        }
        nearest_pair(a, b, i, first, best);
        nearest_pair(a, b, i, second, best);
    }
}

double interior_vertex_depth2(const Mesh& source, const Mesh& solid) {
    double depth = 0;
    for (const Vec& p : source.vertices) {
        if (solid.inside(p)) {
            depth = std::max(depth, solid.point_distance2(p));
        }
    }
    return depth;
}

double interior_edge_depth2(const Mesh& source, const Mesh& solid) {
    // Edges may cross even when every mesh vertex is outside. Partition
    // each candidate edge by its face intersections and test the open spans.
    double depth = 0;
    const Box& target = solid.nodes.front().box;
    for (const Triangle& t : source.faces) {
        for (int i = 0; i < 3; ++i) {
            const Vec& a = t[i];
            const Vec& b = t[(i + 1) % 3];
            Box box;
            box.add(a);
            box.add(b);
            if (box.distance2(target) > 0) {
                continue;
            }
            std::vector<double> cuts{0.0, 1.0};
            for (const Triangle& other : solid.faces) {
                double s;
                if (edge_hit(a, b, other, s)) {
                    cuts.push_back(s);
                }
            }
            if (cuts.size() == 2) {
                continue;
            }
            std::sort(cuts.begin(), cuts.end());
            for (std::size_t k = 1; k < cuts.size(); ++k) {
                if (cuts[k] > cuts[k - 1]) {
                    const Vec p = a + ((cuts[k] + cuts[k - 1]) / 2) * (b - a);
                    if (solid.inside(p)) {
                        depth = std::max(depth, solid.point_distance2(p));
                    }
                }
            }
        }
    }
    return depth;
}

} // namespace

extern "C" {

void* freepose_mesh(const double* vertices, int faces) {
    return new Mesh(vertices, faces);
}

void freepose_delete(void* handle) {
    delete static_cast<Mesh*>(handle);
}

// Exterior separation is exact. Negative values are signed, exact distances
// of interior feature witnesses to the opposite surface.
double freepose_mesh_distance(const void* first, const void* second, double upper) {
    const Mesh& a = *static_cast<const Mesh*>(first);
    const Mesh& b = *static_cast<const Mesh*>(second);
    double best = upper * upper;
    nearest_pair(a, b, 0, 0, best);
    if (a.nodes[0].box.distance2(b.nodes[0].box) == 0) {
        double depth = std::max(interior_vertex_depth2(a, b), interior_vertex_depth2(b, a));
        if (depth > 0) {
            return -std::sqrt(depth);
        }
        if (best == 0) {
            depth = std::max(interior_edge_depth2(a, b), interior_edge_depth2(b, a));
            if (depth > 0) {
                return -std::sqrt(depth);
            }
        }
    }
    return std::sqrt(best);
}

double freepose_point_distance(const void* handle, const double* point) {
    const Mesh& solid = *static_cast<const Mesh*>(handle);
    const Vec p{point[0], point[1], point[2]};
    const double d = std::sqrt(solid.point_distance2(p));
    return solid.inside(p) ? -d : d;
}

}
