#include <pcl/point_types.h>                  //点类型头文件
#include <pcl/features/pfh.h>                 //pfh特征估计类头文件
#include <pcl/common/io.h>
#include <pcl/io/pcd_io.h>  // 不要忘记
#include <pcl/visualization/cloud_viewer.h>
#include <pcl/visualization/pcl_plotter.h>// 直方图的可视化 方法2
#include <pcl/point_cloud.h> //现版本使用PointCloud 需要将<pcl/io/io.h>替换成<pcl/point_cloud.h>
#include <pcl/features/normal_3d.h>
#include <pcl/search/kdtree.h>

// PCLPlotter 使用 vtkChart 绘制直方图，必须注册 VTK 的 ContextOpenGL2 后端工厂，
// 否则 vtkContextDevice2D 会报 "no override found" 并在 plot() 时段错误。
#include <vtkAutoInit.h>
VTK_MODULE_INIT(vtkRenderingContextOpenGL2);

int main(int argc, char **argv)
{
    //其他相关操作

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::io::loadPCDFile ("../ism_test_cat.pcd", *cloud);
    pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>());

    // 估计法线：PFH 必须输入法线，且这里的法线搜索半径要小于下面 PFH 的半径。
    // 注意：ism_test_cat.pcd 的单位不是米（包围盒约 33 x 199 x 66，平均点间距约 1.5），
    // 用 0.03 这样按米设置的半径会找不到任何邻点，导致法线全是 NaN、PFH 全零。
    pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> ne;
    ne.setInputCloud(cloud);
    pcl::search::KdTree<pcl::PointXYZ>::Ptr normals_tree (new pcl::search::KdTree<pcl::PointXYZ> ());
    ne.setSearchMethod(normals_tree);
    ne.setRadiusSearch(5.0);
    ne.compute(*normals);

    //打开点云文件估计法线等


    //创建PFH估计对象pfh，并将输入点云数据集cloud和法线normals传递给它
    pcl::PFHEstimation<pcl::PointXYZ,pcl::Normal,pcl::PFHSignature125> pfh;

    pfh.setInputCloud(cloud);
    pfh.setInputNormals(normals);

    //如果点云是类型为PointNormal,则执行pfh.setInputNormals (cloud);

    //创建一个空的kd树表示法，并把它传递给PFH估计对象。
    //基于已给的输入数据集，建立kdtree
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree (new pcl::search::KdTree<pcl::PointXYZ> ());
    //pcl::KdTreeFLANN<pcl::PointXYZ>::Ptr tree (new pcl::KdTreeFLANN<pcl::PointXYZ> ()); -- older call for PCL 1.5-
    pfh.setSearchMethod(tree); ; //输出数据集pcl::PointCloud<pcl::PFHSignature125>::Ptrpfhs(new pcl::PointCloud<pcl::PFHSignature125>());


    //输出数据集

    pcl::PointCloud<pcl::PFHSignature125>::Ptr pfhs(new pcl::PointCloud<pcl::PFHSignature125>());

    //使用半径在5厘米范围内的所有邻元素。


    //注意：此处使用的半径必须要大于估计表面法线时使用的半径（同样按点云单位，不是米）
    pfh.setRadiusSearch(10.0);//计算pfh特征值


    //计算pfh特征值

    pfh.compute(*pfhs);

    // pfhs->points.size ()应该与input cloud->points.size ()有相同的大小，即每个点都有一个pfh特征向量

       // ========直方图可视化=============================
      pcl::visualization::PCLPlotter plotter;
      // PFHSignature125 的直方图是 125 个 bin（不是 300）。
      // 该重载绘制的是 pfhs->points[0] 这一个点的直方图。
      plotter.addFeatureHistogram(*pfhs, 125);
      plotter.plot();
    return 0;
}