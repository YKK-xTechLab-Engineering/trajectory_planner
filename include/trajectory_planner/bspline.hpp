/*
	FILE: bspline.h
	--------------------------------
	header files for basic bspline operation
*/

#ifndef BSPLINE_H
#define BSPLINE_H
#include <iostream>
#include <Eigen/Eigen>

using std::cout; using std::endl;
namespace trajPlanner{
	class bspline{
	private:
		int degree_ = 0; // polynomial degree
		Eigen::MatrixXd controlPoints_;
		double ts_ = 0.0; // timestep
		Eigen::VectorXd knots_; // time knots
		double duration_ = 0.0; // duration of the whole bspline

	public:
		bspline();
		bspline(int degree, const Eigen::MatrixXd& controlPoints, double ts);
		void initKnots();
		Eigen::VectorXd at(double t);
		double getDuration();
		// true only if this curve can be evaluated: needs at least degree+1 control points
		// and a positive timestep. A default-constructed bspline (no plan yet) is invalid.
		bool valid() const { return this->degree_ >= 0 && this->ts_ > 0.0 && this->controlPoints_.cols() >= this->degree_ + 1; }
		bspline getDerivative();

		static void parameterizeToBspline(double ts, 
										  const std::vector<Eigen::Vector3d>& points, 
										  const std::vector<Eigen::Vector3d>& startEndConditions,
										  Eigen::MatrixXd& controlPoints); // static function to fit a curve with bspine
		Eigen::MatrixXd getControlPoints();
	};
}

#endif