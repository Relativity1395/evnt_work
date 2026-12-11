#pragma once

#include <../third_party/KDTreeVectorOfVectorsAdaptor.h>
#include <../include/Types.hpp>
#include <../include/WeightDist.hpp>
#include <vector>
#include <limits>
#include <array>
#include <algorithm>


#define MAXDELT 50000
#define MIN_EVNT_INIT 100
#define MIN_EVNT_DEATH 100
#define MAXITR 35
#define EPSILON 5
#define MAX_WINDOW_EVENTS 400
#define MAXFEAT 10
//a new feature must collect MIN_EVNT_INT event within this time window to be considered a valid feature
#define MAX_INT_TIME 100000
// Per-feature state / related events tracking
typedef KDTreeVectorOfVectorsAdaptor<std::vector<Eigen::Vector2d>, double, 2> my_kd_tree_t;
using Matches = std::vector<nanoflann::ResultItem<size_t, double>>;


const double r2 = 18;
const int dim = 2;
const int leaf = 10;


struct EventGrid {
    static constexpr int CELL = 16;
    int cols, rows;
    std::vector<std::vector<int>> cells;   // indices into currEvents

    EventGrid(int w, int h)
        : cols((w + CELL - 1) / CELL), rows((h + CELL - 1) / CELL), cells(cols * rows) {}

    void build(const std::vector<Event>& E) {
        for (auto& c : cells) c.clear();   // keeps capacity between batches
        for (int i = 0; i < (int)E.size(); i++) {
            int cx = E[i].position.x() / CELL, cy = E[i].position.y() / CELL;
            if (cx >= 0 && cx < cols && cy >= 0 && cy < rows) cells[cy * cols + cx].push_back(i);
        }
    }

    template <class Fn>
    void forEachInBox(double x0, double y0, double x1, double y1, Fn&& fn) const {
        int cx0 = std::max(0, (int)std::floor(x0 / CELL)), cy0 = std::max(0, (int)std::floor(y0 / CELL));
        int cx1 = std::min(cols - 1, (int)std::floor(x1 / CELL)), cy1 = std::min(rows - 1, (int)std::floor(y1 / CELL));
        for (int cy = cy0; cy <= cy1; cy++)
            for (int cx = cx0; cx <= cx1; cx++)
                for (int idx : cells[cy * cols + cx]) fn(idx);
    }
};

struct WindowLog {
    double windowStart;
    double windowDuration;
    double flowX;
    double flowY;
    double cost;
    double flowChangePx;
    size_t rawEvents;
    size_t usedEvents;
    int iterations;
    int deadCycles;
    int deathReason;
    bool converged;
    int state;
};

class Feature{


    private:
        Eigen::Vector2d position;
        double xi;
        double dti;
        double Ti;
        double cost = 0.0;
        std::vector<Event> previousEvents;
        std::vector<Event> currentEvents;
        Eigen::Vector2d flow;
        Eigen::Vector2d lastReliableFlow = Eigen::Vector2d::Zero();
        std::vector<Eigen::Vector2d> bProp;
        std::vector<Eigen::Vector2d> landmark;
        std::vector<double> t_flow;
        std::vector<WindowLog> windowLogs;
        std::vector<std::vector<Association>> weights;
        bool badHealth = false;
        bool converged = false;
        int deadCycles = 0;
        size_t id;
        int state = 0; //Feature state: INIT/ DEAD/HEALTHY
        int iters = 0;

        size_t rawEventCount = 0;
        double flowChangePx = std::numeric_limits<double>::quiet_NaN();

        //0 = no reason, 1 = init timeout, 2 = convergence failures, 3 = not enough events, 4 = both 2 and 3
        int deathReason = 0;


    public:

    //Feature tracking
        void updateBackPropagation();
        double getDti() const;
        void updatePosition(double deltaTime);
        Feature(Eigen::Vector2d position,
                double Ti,
                double dti,
                std::vector<Event> currentEvents,
                std::vector<Event> previousEvents,
                Eigen::Vector2d flow,
                double xi
            );
        Eigen::Vector2d getFlow() const; 
        bool isWindowComplete(double highestTimestamp) const;
        void setConverged(bool status); 
        void propagatePreviousEvents();
        const std::vector<Eigen::Vector2d>& getLandmark() const;
        void setEvents();
        void findEvents(const EventGrid& grid, const std::vector<Event>& E);
        bool findEventsInit(const EventGrid& grid, const std::vector<Event>& E);
        bool updateTimeWindow(double highestTimestamp);
        void subsampleEvents(size_t maxN);
        void generateKD(my_kd_tree_t& tree);
        double getCost() const {return cost;}
        Eigen::Vector2d getPosition() const;
        void updateFeature();
        double getMedianMagnitude();
        int checkHealth();
        int getDeadCycles() const;
        double calculateCost();
        bool updateFlow();
        bool checkWindow();
        bool checkInitWindow();
        size_t getEventCount() const;
        bool hasConverged() const;
        void setID(size_t newID) { id = newID; }
        size_t getID() const { return id; }
        double getWindowSize() const { return dti;}
        void assignAlive(int newState) {state = newState;}
        int getState() const {return state;}
        double getTi() const {return Ti;}
        void markDead() {badHealth = true;}

        size_t getRawEventCount() const { return rawEventCount; }
        double getFlowChangePx() const { return flowChangePx; }
        int getDeathReason() const { return deathReason; }

        void setRawEventCount(size_t n) { rawEventCount = n; }
        void setFlowChangePx(double value) { flowChangePx = value; }
        void setDeathReason(int reason) { deathReason = reason; }

        void setCost(double value) { cost = value; }

        bool getHealth() const {return badHealth;}
        int getIters() const {return iters;}
        int setIters(bool init){
            if (init){
                iters = 0;
            }else{
                iters++;
            }
            return iters;
        }

        void saveReliableFlow() {
            lastReliableFlow = flow;

            t_flow.push_back(flow.norm());

            if (t_flow.size() > 5) {
                t_flow.erase(t_flow.begin());
            }
        }

        void restoreReliableFlow() {
            flow = lastReliableFlow;
        }

        void recordWindow() {
            windowLogs.push_back({
                Ti,
                dti,
                flow.x(),
                flow.y(),
                cost,
                flowChangePx,
                rawEventCount,
                currentEvents.size(),
                iters,
                deadCycles,
                deathReason,
                converged,
                state
            });
        }

        const std::vector<WindowLog>& getWindowLogs() const {
            return windowLogs;
        }

        void clearWindowLogs() {
            windowLogs.clear();
        }
        
    //3D projection
        void featureProjection(); //takes 2D points and projects them into 3D space


        
};
