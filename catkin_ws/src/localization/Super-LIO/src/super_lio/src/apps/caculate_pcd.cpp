// Offline height projection. Keep the historical CLI name and output filenames.
#include <pcl/io/pcd_io.h>
#include <pcl/filters/voxel_grid.h>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

int main(int argc,char** argv){
    try{
        std::string path;
        double resolution=.05;
        for(int i=1;i<argc;++i){
            std::string arg=argv[i];
            if(arg=="--no-display") continue;
            if(i+1==argc) throw std::invalid_argument("missing argument");
            std::string value=argv[++i];
            if(arg=="--pcd") path=value;
            else if(arg=="--resolution") resolution=std::stod(value);
            // The historical projection did not run these optional filters.
            else if(arg!="--thresh" && arg!="--gaussian-kernel" && arg!="--gaussian-sigma" &&
                    arg!="--median-kernel" && arg!="--num-regions") throw std::invalid_argument(arg);
        }
        if(path.empty() || !(resolution>=.001 && resolution<=1))
            throw std::invalid_argument("caculate_pcd --pcd file.pcd [--resolution meters]");
        using Point=pcl::PointXYZI;
        using Cloud=pcl::PointCloud<Point>;
        Cloud::Ptr cloud(new Cloud);
        if(pcl::io::loadPCDFile<Point>(path,*cloud)<0) return 1;
        pcl::VoxelGrid<Point> filter;
        filter.setInputCloud(cloud);
        float leaf=2*resolution;
        filter.setLeafSize(leaf,leaf,leaf);
        Cloud filtered;
        filter.filter(filtered);
        int w=int(2.8/resolution)+1,h=int(3.2/resolution)+1;
        cv::Mat height=cv::Mat::zeros(h,w,CV_32F),valid=cv::Mat::zeros(h,w,CV_8U);
        for(auto& p:filtered){
            if(!(p.x>=-6.3 && p.x<=-3.5 && p.y>=-2.1 && p.y<=1.1 && std::isfinite(p.z))) continue;
            int x=int((p.x+6.3)/resolution),y=int((p.y+2.1)/resolution);
            if(x>=w || y>=h) continue;
            float& v=height.at<float>(y,x);
            v=valid.at<uchar>(y,x)?(v+p.z)/2:p.z;
            valid.at<uchar>(y,x)=255;
        }
        cv::Mat normalized=cv::Mat::zeros(h,w,CV_8U);
        cv::normalize(height,normalized,0,255,cv::NORM_MINMAX,CV_8U,valid);
        float width=w,rows=h;
        cv::Point2f from[]={{0,0},{width,0},{width,rows},{0,rows}};
        cv::Point2f to[]={{50,0},{width-50,0},{width-20,rows},{20,rows}};
        cv::Mat rectified,color,dx,dy,gradient;
        cv::warpPerspective(normalized,rectified,cv::getPerspectiveTransform(from,to),{w,h});
        cv::applyColorMap(rectified,color,cv::COLORMAP_JET);
        cv::Sobel(rectified,dx,CV_32F,1,0);
        cv::Sobel(rectified,dy,CV_32F,0,1);
        cv::magnitude(dx,dy,gradient);
        std::cout<<"gradient RMS "<<cv::norm(gradient,cv::NORM_L2)/std::sqrt(double(w)*h)<<'\n';
        cv::normalize(gradient,gradient,0,255,cv::NORM_MINMAX,CV_8U);
        return cv::imwrite("normalized_depth_perspective.png",color) &&
               cv::imwrite("gradient_magnitude.png",gradient)?0:1;
    }catch(const std::exception& error){
        std::cerr<<error.what()<<'\n';
        return 1;
    }
}
