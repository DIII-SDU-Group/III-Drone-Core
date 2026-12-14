#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

/*****************************************************************************/
// CV:

#include <opencv2/imgcodecs.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/opencv.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc/imgproc.hpp>

/*****************************************************************************/
// Std:

#include <cstddef>
#include <memory>
#include <optional>
#include <thread>
#include <vector>

/*****************************************************************************/
// III-Drone-Configuration:

#include <iii_drone_configuration/configuration.hpp>

/*****************************************************************************/
// Class
/*****************************************************************************/

namespace iii_drone {
namespace perception {

    /**
     * @brief Class for performing the hough transform on images to detect powerline direction.
     */
    class HoughTransformer {
    public:
        /**
         * @brief Constructor.
         * 
         * @param parameters The hough transformer configuration view.
         */
        HoughTransformer(iii_drone::configuration::Configuration::SharedPtr parameters);

        /**
         * @brief Destructor.
         * 
         * 
         */
        ~HoughTransformer();

        /**
         * @brief Performs the hough transform on the given image.
         * 
         * @param img The image to perform the hough transform on.
         * 
         * @return The hough transform lines.
         */
        const std::vector<cv::Vec2f> GetHoughLines(const cv::Mat img) const;

        /**
         * @brief Computes the hough lines direction angle from hough lines.
         *
         * @param lines The hough lines (rho, theta) in OpenCV's normal form.
         * @param rows The number of rows in the image.
         * @param cols The number of columns in the image.
         * @param angle The theta of the line nearest the image centre.
         *
         * @return False when no line has a finite rho and theta: nothing is
         * selected and angle is left unchanged.
        */
        bool ComputeAngle(
            const std::vector<cv::Vec2f> & lines,
            int rows,
            int cols,
            float & angle
        ) const;

        /**
         * @brief Computes the hough lines direction angle from an image.
         * 
         * @param img The image to perform the hough transform on.
         * @param angle The computed angle output.
         * 
         * @return True if the angle was computed successfully, false otherwise.
        */
        bool ComputeAngle(
            const cv::Mat img,
            float & angle
        ) const;

        /**
         * @brief The index of the line nearest the image centre.
         *
         * The distance is the normal-form distance |x0 cos(theta) +
         * y0 sin(theta) - rho| of the centre (x0, y0): no division, so an
         * image-vertical line (theta = 0) has a finite distance like any
         * other. Lines with a non-finite rho or theta are skipped.
         *
         * @return The index, or no value when no line is usable.
         */
        static std::optional<std::size_t> BestLineIndex(
            const std::vector<cv::Vec2f> & lines,
            int rows,
            int cols
        );

        /**
         * @brief Shared ptr type.
         */
        typedef std::shared_ptr<HoughTransformer> SharedPtr;

    private:
        /**
         * @brief The hough transformer parameter bundle.
         */
        iii_drone::configuration::Configuration::SharedPtr configuration_;


        

    };

} // namespace perception
} // namespace iii_drone
