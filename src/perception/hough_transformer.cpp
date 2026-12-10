/*****************************************************************************/
// Includes
/*****************************************************************************/

#include "iii_drone_core/perception/hough_transformer.hpp"

#include <cmath>
#include <limits>

using namespace iii_drone::perception;

/*****************************************************************************/
// Implementation
/*****************************************************************************/

HoughTransformer::HoughTransformer(iii_drone::configuration::Configuration::SharedPtr parameters) : configuration_(parameters) { }

HoughTransformer::~HoughTransformer() {

	configuration_.reset();

 }

const std::vector<cv::Vec2f> HoughTransformer::GetHoughLines(const cv::Mat img) const {

	cv::Mat edge;

    int canny_low_threshold = configuration_->GetParameter("/perception/hough_transformer/canny_low_threshold").as_int();
    int canny_ratio = configuration_->GetParameter("/perception/hough_transformer/canny_ratio").as_int();
    int canny_kernel_size = configuration_->GetParameter("/perception/hough_transformer/canny_kernel_size").as_int();

	cv::Canny(
		img, 
		edge, 
		canny_low_threshold,
		canny_low_threshold * canny_ratio,
		canny_kernel_size
	); // edge detection

	// Standard Hough Line Transform
    std::vector<cv::Vec2f> lines; // will hold the results of the detection
    cv::HoughLines(
		edge, 
		lines, 
		1, 
		M_PI/180, 
		150, 
		0, 
		0
	); // runs the actual detection

    return lines;

}

bool HoughTransformer::ComputeAngle(
    const std::vector<cv::Vec2f> & lines,
    int rows,
    int cols,
    float & angle
) const {

    // No usable line: nothing is selected and nothing must be published.
    // The former code indexed lines[-1] here when every line was
    // image-vertical (12-08 15-30-16Z, 76 % of the outputs).
    const std::optional<std::size_t> idx = BestLineIndex(lines, rows, cols);
    if (!idx) {
        return false;
    }

    angle = lines[*idx][1];
    return true;

}

bool HoughTransformer::ComputeAngle(
	const cv::Mat img,
	float & angle
) const {

	if (img.empty()) {
		return false;
	}

	const std::vector<cv::Vec2f> lines = GetHoughLines(img);

	return ComputeAngle(
		lines,
		img.rows,
		img.cols,
		angle
	);

}

std::optional<std::size_t> HoughTransformer::BestLineIndex(
    const std::vector<cv::Vec2f> & lines,
    int rows,
    int cols
) {

	std::optional<std::size_t> best_idx;
	double best_dist = std::numeric_limits<double>::infinity();

	const double x0 = 0.5 * static_cast<double>(cols);
	const double y0 = 0.5 * static_cast<double>(rows);

	for (std::size_t i = 0; i < lines.size(); i++) {

		const double rho = lines[i][0];
		const double theta = lines[i][1];

		if (!std::isfinite(rho) || !std::isfinite(theta)) {
			continue;
		}

		// Normal form: the line is x cos(theta) + y sin(theta) = rho.
		const double dist = std::fabs(x0 * std::cos(theta) + y0 * std::sin(theta) - rho);

		if (!std::isfinite(dist)) {
			continue;
		}

		if (!best_idx || dist < best_dist) {
			best_idx = i;
			best_dist = dist;
		}
	}

	return best_idx;

}
