#include<vector>
#include<iostream>
#include<utility>

#include<pcl/visualization/pcl_plotter.h>

// PCLPlotter 使用 vtkChart 绘制图表，必须注册 VTK 的 ContextOpenGL2 后端工厂，
// 否则 vtkContextDevice2D 会报 "no override found" 并在 plot() 时段错误。
#include <vtkAutoInit.h>
VTK_MODULE_INIT(vtkRenderingContextOpenGL2);

//...

int
main ()
{
  //defining a plotter
  pcl::visualization::PCLPlotter * plotter = new pcl::visualization::PCLPlotter ();

  //defining the polynomial function, y = x^2. Index of x^2 is 1, rest is 0
  std::vector<double> func1 (3,0);
  func1[2] = 1;

  //adding the polynomial func1 to the plotter with [-10, 10] as the range in X axis and "y = x^2" as title
  plotter->addPlotData (func1, -10, 10, "y = x^2");

  //display the plot, DONE!
  plotter->plot ();

  return 0;
}