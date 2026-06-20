#pragma once

#include <librealsense2/rs.hpp>

class DepthFilter
{
public:
    DepthFilter();

    rs2::depth_frame process(const rs2::depth_frame& depthFrame);

private:
    rs2::decimation_filter m_decimation;
    rs2::spatial_filter m_spatial;
    rs2::temporal_filter m_temporal;
    rs2::hole_filling_filter m_holeFilling;
};

