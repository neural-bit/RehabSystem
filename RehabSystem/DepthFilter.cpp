#include "DepthFilter.h"

DepthFilter::DepthFilter()
{
    // Decimation: reduce noise
    m_decimation.set_option(RS2_OPTION_FILTER_MAGNITUDE, 2);

    // Spatial smoothing
    m_spatial.set_option(RS2_OPTION_FILTER_MAGNITUDE, 2);
    m_spatial.set_option(RS2_OPTION_FILTER_SMOOTH_ALPHA, 0.5f);
    m_spatial.set_option(RS2_OPTION_FILTER_SMOOTH_DELTA, 20);

    // Temporal smoothing
    m_temporal.set_option(RS2_OPTION_FILTER_SMOOTH_ALPHA, 0.4f);
    m_temporal.set_option(RS2_OPTION_FILTER_SMOOTH_DELTA, 20);

    // Hole filling
    m_holeFilling.set_option(RS2_OPTION_HOLES_FILL, 1);
}

rs2::depth_frame DepthFilter::process(const rs2::depth_frame& depthFrame)
{
    rs2::frame filtered = depthFrame;

    filtered = m_decimation.process(filtered);
    filtered = m_spatial.process(filtered);
    filtered = m_temporal.process(filtered);
    filtered = m_holeFilling.process(filtered);

    return filtered.as<rs2::depth_frame>();
}

