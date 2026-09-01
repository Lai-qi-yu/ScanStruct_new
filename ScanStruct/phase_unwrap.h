#ifndef PHASE_UNWRAP_H
#define PHASE_UNWRAP_H

#include <opencv2/opencv.hpp>

class PhaseDenoise {
public:
    static cv::Mat phaseDenoise(const cv::Mat &phaseMap, double maxDistance,
                                 const cv::Mat &mask = cv::Mat());
    static double computePhaseVariance(const cv::Mat &phaseMap);
};

#endif
