// 官方原版用的是 pcl::visualization::CloudViewer，它的内部线程就是
// PCLVisualizer::spinOnce()，在 PCL 1.12.1 + VTK 9.1 上窗口一打开就段错误。
// 这里改写成 PCLVisualizer + 手写事件循环，保留原例程两个回调的效果：
//   viewerOneOff  : 只执行一次（改背景色、加一个球）
//   viewerPsycho  : 每次循环执行（更新屏幕上的计数文字）
// 循环里用 ProcessEvents + Render 代替 spinOnce，退出用观察者 SetDone(true)，
// 这两条都是绕开上面那个 X11 bug 的必要写法。

#include <pcl/visualization/pcl_visualizer.h>
#include <pcl/io/pcd_io.h>

#include <vtkCallbackCommand.h>
#include <vtkCommand.h>
#include <vtkRenderWindow.h>
#include <vtkRenderWindowInteractor.h>
#include <vtkSmartPointer.h>

#include <chrono>
#include <cstring>
#include <iostream>
#include <sstream>
#include <thread>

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

int
main ()
{
  pcl::PointCloud<pcl::PointXYZRGBA>::Ptr cloud (new pcl::PointCloud<pcl::PointXYZRGBA>);
  if (pcl::io::loadPCDFile ("my_point_cloud.pcd", *cloud) < 0)
  {
    std::cerr << "Could not load my_point_cloud.pcd" << std::endl;
    return (-1);
  }

  pcl::visualization::PCLVisualizer viewer ("Cloud Viewer");
  pcl::visualization::PointCloudColorHandlerRGBField<pcl::PointXYZRGBA> rgb (cloud);
  viewer.addPointCloud<pcl::PointXYZRGBA> (cloud, rgb, "cloud");
  viewer.resetCamera ();

  // ---- 原来的 viewerOneOff：只执行一次 ----
  viewer.setBackgroundColor (1.0, 0.5, 1.0);
  pcl::PointXYZ o;
  o.x = 1.0;
  o.y = 0;
  o.z = 0;
  viewer.addSphere (o, 0.25, "sphere", 0);
  std::cout << "i only run once" << std::endl;

  // 注册 q 键和关闭窗口的高优先级拦截回调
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

  int user_data = 0;
  unsigned count = 0;

  // ---- 原来的 viewerPsycho：每次循环执行 ----
  while (!g_stop_requested)
  {
    std::stringstream ss;
    ss << "Once per viewer loop: " << count++;
    viewer.removeShape ("text", 0);
    viewer.addText (ss.str (), 200, 300, "text", 0);

    user_data++;

    // 代替 spinOnce()：分发一次事件 + 重绘
    viewer.getRenderWindow ()->GetInteractor ()->ProcessEvents ();
    viewer.getRenderWindow ()->Render ();

    // 避免满核空转
    std::this_thread::sleep_for (std::chrono::milliseconds (10));
  }

  return (0);
}
