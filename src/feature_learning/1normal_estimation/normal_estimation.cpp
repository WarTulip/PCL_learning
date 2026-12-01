/*
法线估计实例
    一旦确定邻域以后，查询点的邻域点可以用来估计一个局部特征描述子，它用查询点周围领域点描述采样面的几何特征，
描述几何表面图形的一个重要属性，首先是推断它在坐标系中的方位，也就是估计他的法线，表面法线是表面的一个重要的
属性，在许多领域都有重要的应用，如果用光源来生成符合视觉效果的渲染等。
    
*/

#include <pcl/io/pcd_io.h>
#include <pcl/features/integral_image_normal.h>  //法线估计类头文件
#include <pcl/visualization/cloud_viewer.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/search/kdtree.h>
#include <pcl/features/normal_3d.h>

#include <vtkCallbackCommand.h>
#include <vtkCommand.h>
#include <vtkRenderWindowInteractor.h>
#include <vtkSmartPointer.h>

// PCL 1.12.1 + VTK 9.1 的已知兼容性问题（PCL issue #5237 / VTK issue #18372）：
// 关闭窗口时 VTK 默认的 ExitEvent 处理会调用 TerminateApp()，它会在事件循环结束前
// 销毁 X display；随后事件循环再调用 XPending() 就会访问已释放的连接而段错误。
// 这里注册更高优先级的观察者拦截 ExitEvent，改用 SetDone(true) 让循环正常退出。
static void
onExitEvent (vtkObject* caller, unsigned long, void* clientdata, void*)
{
    auto* interactor = static_cast<vtkRenderWindowInteractor*> (caller);
    static_cast<vtkCallbackCommand*> (clientdata)->SetAbortFlag (1); // 阻止 VTK 默认回调
    interactor->SetDone (true);                                      // 正常结束事件循环
}

int
main ()
 {
    //打开点云代码
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud (new pcl::PointCloud<pcl::PointXYZ>);
    pcl::io::loadPCDFile ("../table_scene_lms400.pcd", *cloud);

    //创建法线估计估计向量
    pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> ne;
    ne.setInputCloud(cloud);
    //创建一个空的KdTree对象，并把它传递给法线估计向量
    //基于给出的输入数据集，KdTree将被建立
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree (new pcl::search::KdTree<pcl::PointXYZ> ());
    ne.setSearchMethod(tree);
    //存储输出数据
    pcl::PointCloud<pcl::Normal>::Ptr cloud_normals (new pcl::PointCloud<pcl::Normal>);
    //使用半径在查询点周围3厘米范围内的所有临近元素
    ne.setRadiusSearch(0.03);
    //计算特征值
    ne.compute(*cloud_normals);
    // cloud_normals->points.size ()应该与input cloud_downsampled->points.size ()有相同的尺寸

    // 存储特征值为点云
    pcl::PCDWriter writer;
    writer.write<pcl::Normal> ( "../table_cloud_normals.pcd" , *cloud_normals, false); // 保存文件
    //可视化
    pcl::visualization::PCLVisualizer viewer("PCL Viewer");
    viewer.setBackgroundColor (0.0, 0.0, 0.0);
    viewer.addPointCloudNormals<pcl::PointXYZ,pcl::Normal>(cloud, cloud_normals); // 将估计的点云表面法线添加到屏幕。

    // 拦截 ExitEvent，保证关闭窗口时干净退出（见文件开头 onExitEvent 的说明）
    vtkSmartPointer<vtkCallbackCommand> exit_command = vtkSmartPointer<vtkCallbackCommand>::New ();
    exit_command->SetCallback (onExitEvent);
    exit_command->SetClientData (exit_command);
    viewer.getRenderWindow ()->GetInteractor ()->AddObserver (vtkCommand::ExitEvent, exit_command, 1.0f);

    // 不要用 while (!viewer.wasStopped()) viewer.spinOnce():
    // PCL 1.12.1 + VTK 9.1 在 Ubuntu 22.04 上 spinOnce() 会因上述 VTK 的 X11 bug 崩溃。
    // spin() 是阻塞式事件循环，窗口关闭后返回（系统自带 pcl_viewer 也是这么用的）。
    viewer.spin ();
    return 0;
}