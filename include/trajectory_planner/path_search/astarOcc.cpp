#include <trajectory_planner/path_search/astarOcc.h>

AStar::~AStar() {
    if (!GridNodeMap_) return;   // never initialised: POOL_SIZE_ is garbage, nothing to free
    for (int i = 0; i < POOL_SIZE_(0); i++) {
        for (int j = 0; j < POOL_SIZE_(1); j++) {
            for (int k = 0; k < POOL_SIZE_(2); k++) {
                delete GridNodeMap_[i][j][k];
            }
            delete[] GridNodeMap_[i][j];
        }
        delete[] GridNodeMap_[i];
    }
    delete[] GridNodeMap_;
    GridNodeMap_ = nullptr;
}

void AStar::initGridMap(std::shared_ptr<mapManager::occMap> occ_map, const Eigen::Vector3i pool_size, double minHeight, double maxHeight) {
    POOL_SIZE_ = pool_size;
    CENTER_IDX_ = pool_size / 2;
    maxHeight_ = maxHeight;
    minHeight_ = minHeight;
    // cout<<"map size: " << POOL_SIZE_(0)<<", "<<POOL_SIZE_(1)<<", "<<POOL_SIZE_(2)<<endl;
    GridNodeMap_ = new GridNodePtr**[POOL_SIZE_(0)];
    for (int i = 0; i < POOL_SIZE_(0); i++) {
        GridNodeMap_[i] = new GridNodePtr*[POOL_SIZE_(1)];
        for (int j = 0; j < POOL_SIZE_(1); j++) {
            GridNodeMap_[i][j] = new GridNodePtr[POOL_SIZE_(2)];
            for (int k = 0; k < POOL_SIZE_(2); k++) {
                GridNodeMap_[i][j][k] = new GridNode;
            }
        }
    }

    grid_map_ = occ_map;
}

double AStar::getDiagHeu(GridNodePtr node1, GridNodePtr node2){
    double dx = abs(node1->index(0) - node2->index(0));
    double dy = abs(node1->index(1) - node2->index(1));
    double dz = abs(node1->index(2) - node2->index(2));

    double h = 0.0;
    int diag = min(min(dx, dy), dz);
    dx -= diag;
    dy -= diag;
    dz -= diag;

    if (dx == 0)
    {
        h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * min(dy, dz) + 1.0 * abs(dy - dz);
    }
    if (dy == 0)
    {
        h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * min(dx, dz) + 1.0 * abs(dx - dz);
    }
    if (dz == 0)
    {
        h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * min(dx, dy) + 1.0 * abs(dx - dy);
    }
    return h;
}

double AStar::getManhHeu(GridNodePtr node1, GridNodePtr node2){
    double dx = abs(node1->index(0) - node2->index(0));
    double dy = abs(node1->index(1) - node2->index(1));
    double dz = abs(node1->index(2) - node2->index(2));

    return dx + dy + dz;
}

double AStar::getEuclHeu(GridNodePtr node1, GridNodePtr node2){
    return (node2->index - node1->index).norm();
}

vector<GridNodePtr> AStar::retrievePath(GridNodePtr current){
    vector<GridNodePtr> path;
    path.push_back(current);

    while (current->cameFrom != NULL)
    {
        current = current->cameFrom;
        path.push_back(current);
    }

    return path;
}

bool AStar::ConvertToIndexAndAdjustStartEndPoints(Vector3d start_pt, Vector3d end_pt, Vector3i &start_idx, Vector3i &end_idx){
    if (!Coord2Index(start_pt, start_idx) || !Coord2Index(end_pt, end_idx))
        return false;

    // start == end: there is no direction to step along, so a blocked point can't be moved out
    if ((start_pt - end_pt).norm() < 1e-6)
        return !checkOccupancy(Index2Coord(start_idx));

    if (checkOccupancy(Index2Coord(start_idx)))
    {
        //ROS_WARN("Start point is insdide an obstacle.");
        do
        {
            start_pt = (start_pt - end_pt).normalized() * step_size_ + start_pt;
            if (!Coord2Index(start_pt, start_idx))
                return false;
        } while (checkOccupancy(Index2Coord(start_idx)));
    }

    if (checkOccupancy(Index2Coord(end_idx)))
    {
        //ROS_WARN("End point is insdide an obstacle.");
        do
        {
            end_pt = (end_pt - start_pt).normalized() * step_size_ + end_pt;
            if (!Coord2Index(end_pt, end_idx))
                return false;
        } while (checkOccupancy(Index2Coord(end_idx)));
    }

    return true;
}
bool AStar::AstarSearch(const double step_size, Vector3d start_pt, Vector3d end_pt){
    std::lock_guard<std::mutex> lock(searchMtx_);
    auto time_1 = rclcpp::Clock().now();
    gridPath_.clear();   // a failed search must never hand back the previous search's path
    if (!GridNodeMap_ || step_size <= 0.0 || !start_pt.allFinite() || !end_pt.allFinite())
    {
        cout<<"[Path Search]: Invalid input (pool not initialised, bad step size, or NaN point)."<<endl;
        return false;
    }
    ++rounds_;

    step_size_ = step_size;
    inv_step_size_ = 1 / step_size;
    center_ = (start_pt + end_pt) / 2;

    Vector3i start_idx, end_idx;
    if (!ConvertToIndexAndAdjustStartEndPoints(start_pt, end_pt, start_idx, end_idx))
    {
        cout<<"[Path Search]: Unable to handle the initial or end point, force return!"<<endl;
        return false;
    }


    GridNodePtr startPtr = GridNodeMap_[start_idx(0)][start_idx(1)][start_idx(2)];
    GridNodePtr endPtr = GridNodeMap_[end_idx(0)][end_idx(1)][end_idx(2)];

    std::priority_queue<GridNodePtr, std::vector<GridNodePtr>, NodeComparator> empty;
    openSet_.swap(empty);

    GridNodePtr neighborPtr = NULL;
    GridNodePtr current = NULL;

    startPtr->index = start_idx;
    startPtr->rounds = rounds_;
    startPtr->gScore = 0;
    startPtr->fScore = getHeu(startPtr, endPtr);
    startPtr->state = GridNode::OPENSET; //put start node in open set
    startPtr->cameFrom = NULL;
    openSet_.push(startPtr); //put start in open set

    endPtr->index = end_idx;

    double tentative_gScore;
    cout << "[BsplineTraj]: Starting Astar search" << endl;
    int num_iter = 0;
    while (!openSet_.empty())
    {
        num_iter++;
        current = openSet_.top();
        openSet_.pop();

        // if ( num_iter < 10000 )
        //     cout << "current=" << current->index.transpose() << endl;

        if (current->index(0) == endPtr->index(0) && current->index(1) == endPtr->index(1) && current->index(2) == endPtr->index(2))
        {
            gridPath_ = retrievePath(current);
            return true;
        }
        current->state = GridNode::CLOSEDSET; //move current node from open set to closed set.
        // cout<< "Grid search"<<endl;
        for (int dx = -1; dx <= 1; dx++)
            for (int dy = -1; dy <= 1; dy++)
                for (int dz = -1; dz <= 1; dz++)
                {
                    if (dx == 0 && dy == 0 && dz == 0){
                        // cout<< "zero"<<endl;
                        continue;
                    }
                    // cout<<"continue" <<endl;
                    // GridNodeMap_[dx][dy][dz] = new GridNode;
                    // cout<<"grid" <<endl;
                    // if (!GridNodeMap_[dx][dy][dz]) {
                    //     cout<<"error"<<endl;
                    //     cout << "[ERROR] Failed to allocate memory at (" << dx << ", " << dy << ", " << dz << ")" << endl;
                    // }
                    // cout<<"checkpoint"<<endl;
                    Vector3i neighborIdx;
                    neighborIdx(0) = (current->index)(0) + dx;
                    neighborIdx(1) = (current->index)(1) + dy;
                    neighborIdx(2) = (current->index)(2) + dz;

                    if (neighborIdx(0) < 1 || neighborIdx(0) >= POOL_SIZE_(0) - 1 || neighborIdx(1) < 1 || neighborIdx(1) >= POOL_SIZE_(1) - 1 || neighborIdx(2) < 1 || neighborIdx(2) >= POOL_SIZE_(2) - 1)
                    {
                        // cout<<"failed" <<endl;
                        continue;
                    }
                    // cout<<"checking"<<endl;
                    neighborPtr = GridNodeMap_[neighborIdx(0)][neighborIdx(1)][neighborIdx(2)];
                    // if (!neighborPtr) {
                    //     cout << "[WARNING] Encountered unallocated neighbor at index: " << neighborIdx.transpose() << endl;
                    //     continue;
                    // }

                    neighborPtr->index = neighborIdx;

                    bool flag_explored = neighborPtr->rounds == rounds_;
                    // cout<< "explored: "<< flag_explored <<endl;

                    if (flag_explored && neighborPtr->state == GridNode::CLOSEDSET)
                    {
                        // cout << "explored" <<endl;
                        continue; //in closed set.
                    }
                    // cout<<"cleared"<<endl;
                    neighborPtr->rounds = rounds_;

                    if (Index2Coord(neighborPtr->index)(2) > maxHeight_ or Index2Coord(neighborPtr->index)(2) < minHeight_){
                        // cout<< "height failed"<<endl;
                        continue;
                    }

                    if (checkOccupancy(Index2Coord(neighborPtr->index)))
                    {
                        // cout<< "occ failed"<<endl;
                        continue;
                    }
                    
                    double static_cost = sqrt(dx * dx + dy * dy + dz * dz);
                    tentative_gScore = current->gScore + static_cost;
                    if (!flag_explored)
                    {
                        //discover a new node
                        neighborPtr->state = GridNode::OPENSET;
                        neighborPtr->cameFrom = current;
                        neighborPtr->gScore = tentative_gScore;
                        neighborPtr->fScore = tentative_gScore + getHeu(neighborPtr, endPtr);
                        openSet_.push(neighborPtr); //put neighbor in open set and record it.
                        // cout<< "added new to openset" <<endl;
                    }
                    else if (tentative_gScore < neighborPtr->gScore)
                    { //in open set and need update
                        neighborPtr->cameFrom = current;
                        neighborPtr->gScore = tentative_gScore;
                        neighborPtr->fScore = tentative_gScore + getHeu(neighborPtr, endPtr);
                        // cout<< "nothing to openset" <<endl;
                    }
                }
        auto time_2 = rclcpp::Clock().now();
        if ((time_2 - time_1).seconds() > 0.2)
        {
            cout<<"[Path Search]: Failed in A star path searching !!! 0.2 seconds time limit exceeded."<<endl;
            return false;
        }
    }

    auto time_2 = rclcpp::Clock().now();

    // if ((time_2 - time_1).seconds() > 0.1)
    // {
    cout<<"[Path Search]: Time consume in A star path finding is : " << (time_2 - time_1).seconds()<<" after iter: "<< num_iter <<endl;
    return false;
    // }
}

// bool AStar::AstarSearch(const double step_size, Eigen::Vector3d start_pt, Eigen::Vector3d end_pt) {
//     auto start_time = rclcpp::Clock().now();
//     ++rounds_;

//     step_size_ = step_size;
//     inv_step_size_ = 1 / step_size;
//     center_ = (start_pt + end_pt) / 2;

//     Eigen::Vector3i start_idx, end_idx;
//     if (!ConvertToIndexAndAdjustStartEndPoints(start_pt, end_pt, start_idx, end_idx)) {
//         cout<<"[Path Search]: Unable to handle the start or end point, force return!"<<endl;
//         return false;
//     }

//     GridNodePtr startPtr = GridNodeMap_[start_idx(0)][start_idx(1)][start_idx(2)];
//     GridNodePtr endPtr = GridNodeMap_[end_idx(0)][end_idx(1)][end_idx(2)];

//     std::priority_queue<GridNodePtr, std::vector<GridNodePtr>, NodeComparator> empty;
//     openSet_.swap(empty);

//     GridNodePtr neighborPtr = NULL;
//     GridNodePtr current = NULL;

//     startPtr->index = start_idx;
//     startPtr->rounds = rounds_;
//     startPtr->gScore = 0;
//     startPtr->fScore = getHeu(startPtr, endPtr);
//     startPtr->state = GridNode::OPENSET;
//     startPtr->cameFrom = NULL;
//     openSet_.push(startPtr);

//     endPtr->index = end_idx;

//     double tentative_gScore;
//     int num_iter = 0;

//     while (!openSet_.empty()) {
//         auto current = openSet_.top();
//         openSet_.pop();

//         if (current->index == endPtr->index) {
//             gridPath_ = retrievePath(current);
//             return true;
//         }

//         current->state = GridNode::CLOSEDSET;

//         for (int dx = -1; dx <= 1; dx++) {
//             for (int dy = -1; dy <= 1; dy++) {
//                 for (int dz = -1; dz <= 1; dz++) {
//                     if (dx == 0 && dy == 0 && dz == 0) {
//                         continue;
//                     }

//                     Eigen::Vector3i neighborIdx = current->index + Eigen::Vector3i(dx, dy, dz);

//                     if (neighborIdx(0) < 1 || neighborIdx(0) >= POOL_SIZE_(0) - 1 ||
//                         neighborIdx(1) < 1 || neighborIdx(1) >= POOL_SIZE_(1) - 1 ||
//                         neighborIdx(2) < 1 || neighborIdx(2) >= POOL_SIZE_(2) - 1) {
//                         continue;
//                     }

//                     auto neighborPtr = GridNodeMap_[neighborIdx(0)][neighborIdx(1)][neighborIdx(2)];
//                     neighborPtr->index = neighborIdx;

//                     if (neighborPtr->rounds == rounds_ && neighborPtr->state == GridNode::CLOSEDSET) {
//                         continue;
//                     }

//                     if (Index2Coord(neighborPtr->index)(2) > maxHeight_ || Index2Coord(neighborPtr->index)(2) < minHeight_) {
//                         continue;
//                     }

//                     if (checkOccupancy(Index2Coord(neighborPtr->index))) {
//                         continue;
//                     }

//                     double tentative_gScore = current->gScore + sqrt(dx * dx + dy * dy + dz * dz);

//                     if (neighborPtr->rounds != rounds_) {
//                         neighborPtr->state = GridNode::OPENSET;
//                         neighborPtr->cameFrom = current;
//                         neighborPtr->gScore = tentative_gScore;
//                         neighborPtr->fScore = tentative_gScore + getEuclHeu(neighborPtr, endPtr);
//                         openSet_.push(neighborPtr);
//                     } else if (tentative_gScore < neighborPtr->gScore) {
//                         neighborPtr->cameFrom = current;
//                         neighborPtr->gScore = tentative_gScore;
//                         neighborPtr->fScore = tentative_gScore + getEuclHeu(neighborPtr, endPtr);
//                     }
//                 }
//             }
//         }

//         auto current_time = rclcpp::Clock().now();
//         if ((current_time - start_time).seconds() > 0.2) {
//             cout<<"[Path Search]: Time limit exceeded during A* search!"<<endl;
//             return false;
//         }
//     }

//     return false;
// }

std::vector<Eigen::Vector3d> AStar::getPath() {
    std::vector<Eigen::Vector3d> path;

    for (auto ptr : gridPath_) {
        path.push_back(Index2Coord(ptr->index));
    }

    std::reverse(path.begin(), path.end());
    return path;
}

