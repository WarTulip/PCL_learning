// FPFH（Fast Point Feature Histogram）简单例程
//
// 对应 FPFH.cpp 里的官方骨架，这里补齐了 IO、法线估计、main 和输出。
//
// 流程：
//   1. 读取 ism_test_cat.pcd
//   2. 用 NormalEstimation 估计法线
//   3. 用 FPFHEstimation 计算每个点的 33 维 FPFH
//   4. 打印第 0 个点的描述子，并保存 fpfh_descriptors.pcd
//
// 三个容易踩的坑：
//   - FPFH 必须输入法线（setInputNormals）。
//   - FPFH 的搜索半径必须大于法线估计半径。
//   - ism_test_cat.pcd 的单位不是米，平均点间距约 1.5；这里法线半径用 5.0，
//     FPFH 半径用 10.0，不能照搬官方教程里按米写的 0.03 / 0.05。
//
// 另外：apt 版 PCL 1.12.1 不要 include <pcl/io/io.h>，直接用 pcd_io.h。

#include <cmath>
#include <iomanip>
#include <iostream>
#include <string>

#include <pcl/features/fpfh.h>
#include <pcl/features/normal_3d.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/kdtree.h>

int main(int argc, char** argv) {
  const std::string cloud_path = argc > 1 ? argv[1] : "../ism_test_cat.pcd";

  // 1. 读取点云
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(
      new pcl::PointCloud<pcl::PointXYZ>);
  if (pcl::io::loadPCDFile<pcl::PointXYZ>(cloud_path, *cloud) != 0) {
    std::cerr << "加载点云失败: " << cloud_path << "\n";
    return 1;
  }
  std::cout << "点云点数: " << cloud->size() << "\n";

  // 2. 估计法线
  //    FPFH 依赖法线方向；法线半径要比 FPFH 半径小。
  pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> normal_estimator;
  normal_estimator.setInputCloud(cloud);

  pcl::search::KdTree<pcl::PointXYZ>::Ptr normal_tree(
      new pcl::search::KdTree<pcl::PointXYZ>);
  normal_estimator.setSearchMethod(normal_tree);
  normal_estimator.setRadiusSearch(5.0);

  pcl::PointCloud<pcl::Normal>::Ptr normals(
      new pcl::PointCloud<pcl::Normal>);
  normal_estimator.compute(*normals);
  std::cout << "法线点数: " << normals->size() << "\n";

  // 3. 计算 FPFH
  pcl::FPFHEstimation<pcl::PointXYZ, pcl::Normal, pcl::FPFHSignature33>
      fpfh;
  fpfh.setInputCloud(cloud);
  fpfh.setInputNormals(normals);

  pcl::search::KdTree<pcl::PointXYZ>::Ptr fpfh_tree(
      new pcl::search::KdTree<pcl::PointXYZ>);
  fpfh.setSearchMethod(fpfh_tree);
  fpfh.setRadiusSearch(10.0);  // 必须 > 法线的 5.0

  pcl::PointCloud<pcl::FPFHSignature33>::Ptr descriptors(
      new pcl::PointCloud<pcl::FPFHSignature33>);
  fpfh.compute(*descriptors);

  std::cout << "FPFH 描述子数量: " << descriptors->size() << " (每个 "
            << pcl::FPFHSignature33::descriptorSize() << " 维)\n";

  if (descriptors->empty() ||
      descriptors->size() != cloud->size()) {
    std::cerr << "描述子数量与点云数量不一致\n";
    return 1;
  }

  // 4. 打印第 0 个点的 33 维描述子（3 行 x 11 列）
  const pcl::FPFHSignature33& first = descriptors->points[0];
  std::cout << "第 0 个点的 FPFH:\n";
  for (int i = 0; i < pcl::FPFHSignature33::descriptorSize(); ++i) {
    std::cout << std::fixed << std::setprecision(4) << std::setw(9)
              << first.histogram[i];
    if ((i + 1) % 11 == 0)
      std::cout << "\n";
  }

  // 简单检查：半径设置合理时，至少第一个 bin 不应是 NaN
  if (!std::isfinite(first.histogram[0])) {
    std::cerr << "描述子包含 NaN，检查法线半径和 FPFH 半径\n";
    return 1;
  }

  // 5. 保存所有描述子，PCD 里的字段名是 fpfh
  if (pcl::io::savePCDFileBinary("fpfh_descriptors.pcd", *descriptors) == 0)
    std::cout << "已保存: fpfh_descriptors.pcd\n";
  else
    std::cerr << "保存 fpfh_descriptors.pcd 失败\n";

  return 0;
}
