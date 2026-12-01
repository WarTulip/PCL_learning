#include <iostream>
#include <vector>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/visualization/pcl_visualizer.h>
#include <pcl/filters/filter_indices.h> // for pcl::removeNaNFromPointCloud
#include <pcl/segmentation/min_cut_segmentation.h>

#include <vtkCallbackCommand.h>
#include <vtkCommand.h>
#include <vtkRenderWindow.h>
#include <vtkRenderWindowInteractor.h>
#include <vtkSmartPointer.h>

#include <cstring>

// PCL 1.12.1 + VTK 9.1（Ubuntu 22.04）的已知兼容性 bug（PCL #5237 / VTK #18372）：
// spinOnce()/spin() 退出时会走 VTK 的 TerminateApp()，它销毁 X display，而事件循环
// 随后仍调用 XPending()，访问已释放的连接直接段错误。按 q 键同样会触发。
// 这里用更高优先级的观察者拦截 q 键和关闭窗口事件，只调用 SetDone(true) 让事件循环
// 正常退出；SetAbortFlag(1) 用来阻止 PCL/VTK 默认的 TerminateApp 路径。
static bool g_stop_requested = false;

static void
exitEventCallback (vtkObject* caller, unsigned long, void* clientdata, void*)
{
  auto* interactor = static_cast<vtkRenderWindowInteractor*> (caller);
  static_cast<vtkCallbackCommand*> (clientdata)->SetAbortFlag (1);
  interactor->SetDone (true);
  g_stop_requested = true;
}

static void
keyboardEventCallback (vtkObject* caller, unsigned long, void* clientdata, void*)
{
  auto* interactor = static_cast<vtkRenderWindowInteractor*> (caller);
  const char* sym = interactor->GetKeySym ();
  if (sym && (std::strcmp (sym, "q") == 0 || std::strcmp (sym, "Q") == 0))
  {
    static_cast<vtkCallbackCommand*> (clientdata)->SetAbortFlag (1);
    interactor->SetDone (true);
    g_stop_requested = true;
  }
}

int main ()
{
  pcl::PointCloud <pcl::PointXYZ>::Ptr cloud (new pcl::PointCloud <pcl::PointXYZ>);
  if ( pcl::io::loadPCDFile <pcl::PointXYZ> ("min_cut_segmentation_tutorial.pcd", *cloud) == -1 )
  {
    std::cout << "Cloud reading failed." << std::endl;
    return (-1);
  }

  pcl::IndicesPtr indices (new std::vector <int>);
  pcl::removeNaNFromPointCloud(*cloud, *indices);

  pcl::MinCutSegmentation<pcl::PointXYZ> seg;
  seg.setInputCloud (cloud);
  seg.setIndices (indices);

  pcl::PointCloud<pcl::PointXYZ>::Ptr foreground_points(new pcl::PointCloud<pcl::PointXYZ> ());
  pcl::PointXYZ point;
  point.x = 68.97;
  point.y = -18.55;
  point.z = 0.57;
  foreground_points->points.push_back(point);
  seg.setForegroundPoints (foreground_points);

  seg.setSigma (0.25);
  seg.setRadius (3.0433856);
  seg.setNumberOfNeighbours (14);
  seg.setSourceWeight (0.8);

  std::vector <pcl::PointIndices> clusters;
  seg.extract (clusters);

  std::cout << "Maximum flow is " << seg.getMaxFlow () << std::endl;

  pcl::PointCloud <pcl::PointXYZRGB>::Ptr colored_cloud = seg.getColoredCloud ();

  // CloudViewer 内部线程用的就是 PCLVisualizer::spinOnce()，在 PCL 1.12.1 + VTK 9.1
  // 上窗口一打开就段错误，所以换成 PCLVisualizer + 手工注册 RGB 颜色处理器。
  pcl::visualization::PCLVisualizer viewer ("Cluster viewer");
  viewer.setBackgroundColor (0, 0, 0);
  pcl::visualization::PointCloudColorHandlerRGBField<pcl::PointXYZRGB> rgb (colored_cloud);
  viewer.addPointCloud<pcl::PointXYZRGB> (colored_cloud, rgb, "colored_cloud");
  viewer.setPointCloudRenderingProperties (pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 1, "colored_cloud");
  viewer.resetCamera ();

  // 注册 q 键和关闭窗口的高优先级拦截回调（见文件开头说明）
  vtkRenderWindowInteractor* interactor = viewer.getRenderWindow ()->GetInteractor ();

  vtkSmartPointer<vtkCallbackCommand> key_callback = vtkSmartPointer<vtkCallbackCommand>::New ();
  key_callback->SetCallback (keyboardEventCallback);
  key_callback->SetClientData (key_callback);
  interactor->AddObserver (vtkCommand::KeyPressEvent, key_callback, 1.0f);
  interactor->AddObserver (vtkCommand::CharEvent, key_callback, 1.0f);

  vtkSmartPointer<vtkCallbackCommand> exit_callback = vtkSmartPointer<vtkCallbackCommand>::New ();
  exit_callback->SetCallback (exitEventCallback);
  exit_callback->SetClientData (exit_callback);
  interactor->AddObserver (vtkCommand::ExitEvent, exit_callback, 1.0f);

  // 不要用 while (!viewer.wasStopped ()) viewer.spinOnce ():
  // PCL 1.12.1 + VTK 9.1 上 spinOnce() 第一次调用就会因上面的 X11 bug 段错误。
  // spin() 是阻塞式事件循环，按 q 或关闭窗口后由上面的观察者用 SetDone(true) 正常退出。
  viewer.spin ();

  return (0);
}