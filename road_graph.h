#include <vector>

namespace cc = carla::client;
namespace cg = carla::geom;

struct Edge {
    int to;
    double length;
    std::vector<cg::Location> points;
};


class RoadGraph {
 public:
  explicit RoadGraph(const cc::Map &map, double resolution = 0.5);
  bool Plan(const cc::Map &map, const cg::Location &start, const cg::Location &goal,
            std::vector<cg::Location> &path) const;
 private:
  int NodeId(const cg::Location &loc);     // find or create the node at this location
  std::vector<cg::Location> nodes_;        // node index → location
  std::vector<std::vector<Edge>> adj_;     // adjacency list: adj_[i] = edges leaving node i
  std::map<std::tuple<int,int,int>, int> node_index_;   // rounded location → node index
  double res_;
};


