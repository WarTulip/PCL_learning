#include <iostream>
#include <pcl/io/pcd_io.h>
#include <pcl/features/normal_3d.h>
#include <pcl/features/feature.h>
#include <pcl/visualization/pcl_visualizer.h>
#include <pcl/features/fpfh.h>
#include <pcl/features/impl/fpfh.hpp>
#include <pcl/recognition/implicit_shape_model.h>
#include <pcl/recognition/impl/implicit_shape_model.hpp>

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

int
main (int argc, char** argv)
{
  if (argc < 5 || argc % 2 == 0) // needs at least one training cloud with class id, plus testing cloud with class id (plus name of executable)
    return (-1);

  unsigned int number_of_training_clouds = (argc - 3) / 2;

  pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> normal_estimator;
  normal_estimator.setRadiusSearch (25.0);

  std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> training_clouds;
  std::vector<pcl::PointCloud<pcl::Normal>::Ptr> training_normals;
  std::vector<unsigned int> training_classes;

  for (unsigned int i_cloud = 0; i_cloud < number_of_training_clouds - 1; i_cloud++)
  {
    pcl::PointCloud<pcl::PointXYZ>::Ptr tr_cloud(new pcl::PointCloud<pcl::PointXYZ> ());
    if ( pcl::io::loadPCDFile <pcl::PointXYZ> (argv[i_cloud * 2 + 1], *tr_cloud) == -1 )
      return (-1);

    pcl::PointCloud<pcl::Normal>::Ptr tr_normals (new pcl::PointCloud<pcl::Normal>);
    normal_estimator.setInputCloud (tr_cloud);
    normal_estimator.compute (*tr_normals);

    unsigned int tr_class = static_cast<unsigned int> (strtol (argv[i_cloud * 2 + 2], 0, 10));

    training_clouds.push_back (tr_cloud);
    training_normals.push_back (tr_normals);
    training_classes.push_back (tr_class);
  }

  pcl::FPFHEstimation<pcl::PointXYZ, pcl::Normal, pcl::Histogram<153> >::Ptr fpfh
    (new pcl::FPFHEstimation<pcl::PointXYZ, pcl::Normal, pcl::Histogram<153> >);
  fpfh->setRadiusSearch (30.0);
  pcl::Feature< pcl::PointXYZ, pcl::Histogram<153> >::Ptr feature_estimator(fpfh);

  pcl::ism::ImplicitShapeModelEstimation<153, pcl::PointXYZ, pcl::Normal> ism;
  ism.setFeatureEstimator(feature_estimator);
  ism.setTrainingClouds (training_clouds);
  ism.setTrainingNormals (training_normals);
  ism.setTrainingClasses (training_classes);
  ism.setSamplingSize (2.0f);

  pcl::ism::ImplicitShapeModelEstimation<153, pcl::PointXYZ, pcl::Normal>::ISMModelPtr model (new pcl::features::ISMModel);
  ism.trainISM (model);

  std::string file ("trained_ism_model.txt");
  model->saveModelToFile (file);

  model->loadModelFromfile (file);

  unsigned int testing_class = static_cast<unsigned int> (strtol (argv[argc - 1], 0, 10));
  pcl::PointCloud<pcl::PointXYZ>::Ptr testing_cloud (new pcl::PointCloud<pcl::PointXYZ> ());
  if ( pcl::io::loadPCDFile <pcl::PointXYZ> (argv[argc - 2], *testing_cloud) == -1 )
    return (-1);

  pcl::PointCloud<pcl::Normal>::Ptr testing_normals (new pcl::PointCloud<pcl::Normal>);
  normal_estimator.setInputCloud (testing_cloud);
  normal_estimator.compute (*testing_normals);

  pcl::features::ISMVoteList<pcl::PointXYZ>::Ptr vote_list = ism.findObjects (
    model,
    testing_cloud,
    testing_normals,
    testing_class);

  double radius = model->sigmas_[testing_class] * 10.0;
  double sigma = model->sigmas_[testing_class];
  std::vector<pcl::ISMPeak, Eigen::aligned_allocator<pcl::ISMPeak> > strongest_peaks;
  vote_list->findStrongestPeaks (strongest_peaks, testing_class, radius, sigma);

  pcl::PointCloud <pcl::PointXYZRGB>::Ptr colored_cloud (new pcl::PointCloud<pcl::PointXYZRGB>);
  colored_cloud->height = 0;
  colored_cloud->width = 1;

  pcl::PointXYZRGB point;
  point.r = 255;
  point.g = 255;
  point.b = 255;

  for (std::size_t i_point = 0; i_point < testing_cloud->size (); i_point++)
  {
    point.x = (*testing_cloud)[i_point].x;
    point.y = (*testing_cloud)[i_point].y;
    point.z = (*testing_cloud)[i_point].z;
    colored_cloud->points.push_back (point);
  }
  colored_cloud->height += testing_cloud->size ();

  point.r = 255;
  point.g = 0;
  point.b = 0;
  for (std::size_t i_vote = 0; i_vote < strongest_peaks.size (); i_vote++)
  {
    point.x = strongest_peaks[i_vote].x;
    point.y = strongest_peaks[i_vote].y;
    point.z = strongest_peaks[i_vote].z;
    colored_cloud->points.push_back (point);
  }
  colored_cloud->height += strongest_peaks.size ();

  // 不要用 CloudViewer：它内部线程就是用 PCLVisualizer::spinOnce() 驱动事件循环，
  // PCL 1.12.1 + VTK 9.1 上窗口一打开就段错误（栈：XPending ← StartEventLoop ← spinOnce）。
  // 改用 PCLVisualizer + spin()，按 q 或关闭窗口由下面的观察者用 SetDone(true) 正常退出。
  pcl::visualization::PCLVisualizer viewer ("Result viewer");
  viewer.setBackgroundColor (0.0, 0.0, 0.0);
  pcl::visualization::PointCloudColorHandlerRGBField<pcl::PointXYZRGB> rgb_handler (colored_cloud);
  viewer.addPointCloud<pcl::PointXYZRGB> (colored_cloud, rgb_handler, "result");
  viewer.setPointCloudRenderingProperties (pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 3, "result");
  // 默认相机在原点朝 +z 看，而点云范围很大（y 约 -78~121，z 约 -1~65），必须自动适配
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

  viewer.spin ();

  return (0);
}