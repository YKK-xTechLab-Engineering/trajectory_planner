/*
	FILE: astarOcc.h
	---------------------------
	header only file for A star search in occupancy grid map. This is used for bspline optimization
*/

#ifndef ASTAROCC_H
#define ASTAROCC_H
#include <map_manager/occupancyMap.hpp>
#include <limits>
#include <mutex>
using namespace std;
using namespace Eigen;

constexpr double inf = std::numeric_limits<double>::infinity(); // was "1 >> 20", which is 0
struct GridNode;
typedef GridNode *GridNodePtr;
struct GridNode{
	enum enum_state{
		OPENSET = 1,
		CLOSEDSET = 2,
		UNDEFINED = 3
	};

	int rounds{0}; // Distinguish every call
	enum enum_state state{
		UNDEFINED
	};
	Eigen::Vector3i index;

	double gScore{inf}, fScore{inf};
	GridNodePtr cameFrom{NULL};
};

class NodeComparator {
public:
    bool operator()(const GridNodePtr& node1, const GridNodePtr& node2) const {
        if (!node1 || !node2) {
            cout << "[ERROR] NodeComparator received a null pointer!" << endl;
            return false; // Handle null safety, avoid crashes
        }
        return node1->fScore > node2->fScore;  // Ensure priority queue gives the lowest cost first
    }
};

class AStar{
private:
    double minHeight_ = 0.0;
    double maxHeight_ = 3.0;
	std::shared_ptr<mapManager::occMap> grid_map_;

	inline void coord2gridIndexFast(const double x, const double y, const double z, int &id_x, int &id_y, int &id_z);

	double getDiagHeu(GridNodePtr node1, GridNodePtr node2);
	double getManhHeu(GridNodePtr node1, GridNodePtr node2);
	double getEuclHeu(GridNodePtr node1, GridNodePtr node2);
	inline double getHeu(GridNodePtr node1, GridNodePtr node2);

	bool ConvertToIndexAndAdjustStartEndPoints(const Eigen::Vector3d start_pt, const Eigen::Vector3d end_pt, Eigen::Vector3i &start_idx, Eigen::Vector3i &end_idx);

	inline Eigen::Vector3d Index2Coord(const Eigen::Vector3i &index) const;
	inline bool Coord2Index(const Eigen::Vector3d &pt, Eigen::Vector3i &idx) const;

	inline bool checkOccupancy(const Eigen::Vector3d &pos) { return grid_map_->isInflatedOccupied(pos); }

	std::vector<GridNodePtr> retrievePath(GridNodePtr current);

	double step_size_, inv_step_size_;
	Eigen::Vector3d center_;
	Eigen::Vector3i CENTER_IDX_, POOL_SIZE_;
	const double tie_breaker_ = 1.0 + 1.0 / 10000;

	std::vector<GridNodePtr> gridPath_;

	GridNodePtr ***GridNodeMap_{nullptr};
	std::mutex searchMtx_;   // one search at a time: the node pool / open set are shared state
	std::priority_queue<GridNodePtr, std::vector<GridNodePtr>, NodeComparator> openSet_;

	int rounds_{0};

public:
	typedef std::shared_ptr<AStar> Ptr;
	AStar(){};
	~AStar();

	void initGridMap(std::shared_ptr<mapManager::occMap> occ_map, const Eigen::Vector3i pool_size, double minHeight=0.0, double maxHeight=3.0);
	bool AstarSearch(const double step_size, Eigen::Vector3d start_pt, Eigen::Vector3d end_pt);
	std::vector<Eigen::Vector3d> getPath();
};

inline double AStar::getHeu(GridNodePtr node1, GridNodePtr node2)
{
	return tie_breaker_ * getDiagHeu(node1, node2);
}

inline Eigen::Vector3d AStar::Index2Coord(const Eigen::Vector3i &index) const
{
	return ((index - CENTER_IDX_).cast<double>() * step_size_) + center_;
};

inline bool AStar::Coord2Index(const Eigen::Vector3d &pt, Eigen::Vector3i &idx) const
{
	const Eigen::Vector3d f = (pt - center_) * inv_step_size_;
	if (!f.allFinite())
	{
		std::cerr << "[Error]: A* got a non-finite point, rejecting it" << std::endl;
		return false;
	}
	// round to nearest (the old "+0.5 then cast" truncated negative values toward zero)
	idx = f.array().round().cast<int>().matrix() + CENTER_IDX_;

	if (idx(0) < 0 || idx(0) >= POOL_SIZE_(0) || idx(1) < 0 || idx(1) >= POOL_SIZE_(1) || idx(2) < 0 || idx(2) >= POOL_SIZE_(2))
	{
		std::cerr << "[Error]: Ran out of pool, index=" << idx(0) << " " << idx(1) << " " << idx(2) << std::endl;
		return false;
	}

	return true;
};


#endif
