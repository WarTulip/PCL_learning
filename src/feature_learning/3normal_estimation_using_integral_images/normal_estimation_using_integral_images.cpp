/*
    使用积分图进行法线估计
*/

#include <pcl/visualization/pcl_visualizer.h>
#include <iostream>
#include <pcl/common/io.h>
#include <pcl/io/pcd_io.h>
#include <pcl/features/integral_image_normal.h>

#include <vtkCallbackCommand.h>
#include <vtkCommand.h>
#include <vtkRenderWindowInteractor.h>
#include <vtkSmartPointer.h>

// PCL 1.12.1 + VTK 9.1 的已知 bug：关闭窗口时 VTK 默认的 ExitEvent 处理会提前销毁
// X display，事件循环随后访问已释放的连接而段错误。用高优先级观察者改为 SetDone(true)。
static void
onExitEvent (vtkObject* caller, unsigned long, void* clientdata, void*)
{
    auto* interactor = static_cast<vtkRenderWindowInteractor*> (caller);
    static_cast<vtkCallbackCommand*> (clientdata)->SetAbortFlag (1);
    interactor->SetDone (true);
}

int
main ()
{
    // load point cloud
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud (new pcl::PointCloud<pcl::PointXYZ>);
    pcl::io::loadPCDFile ("../table_scene_mug_stereo_textured.pcd", *cloud);
    
    // estimate normals
    pcl::PointCloud<pcl::Normal>::Ptr normals (new pcl::PointCloud<pcl::Normal>);

    pcl::IntegralImageNormalEstimation<pcl::PointXYZ, pcl::Normal> ne;
    // 注意：PCL 1.12.1 + Eigen 3.4 下 AVERAGE_3D_GRADIENT / SIMPLE_3D_GRADIENT /
    // COVARIANCE_MATRIX 都会在 IntegralImage2D::computeIntegralImages 里触发 Eigen 断言
    // （integral_image2D.hpp 中 ElementType::Zero(width_ + 1) 把运行时宽度传给了固定长度 3）。
    // AVERAGE_DEPTH_CHANGE 使用 1D 积分图特化，不受该 bug 影响。
    // 如需运行原教程的 AVERAGE_3D_GRADIENT，需要把 PCL 升级到 1.13+。
    ne.setNormalEstimationMethod (ne.AVERAGE_DEPTH_CHANGE);
    ne.setMaxDepthChangeFactor(0.02f);
    ne.setNormalSmoothingSize(10.0f);
    ne.setInputCloud(cloud);
    ne.compute(*normals);

    // visualize normals
    pcl::visualization::PCLVisualizer viewer("PCL Viewer");
    viewer.setBackgroundColor (0.0, 0.0, 0.5);
    viewer.addPointCloudNormals<pcl::PointXYZ,pcl::Normal>(cloud, normals);

    // 拦截 ExitEvent，保证关闭窗口时干净退出（原因见文件开头的说明）
    vtkSmartPointer<vtkCallbackCommand> exit_command = vtkSmartPointer<vtkCallbackCommand>::New ();
    exit_command->SetCallback (onExitEvent);
    exit_command->SetClientData (exit_command);
    viewer.getRenderWindow ()->GetInteractor ()->AddObserver (vtkCommand::ExitEvent, exit_command, 1.0f);

    // 不要用 spinOnce()：PCL 1.12.1 + VTK 9.1 上会段错误，改用阻塞式 spin()
    viewer.spin ();
    return 0;
}