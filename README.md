# LIO-SAM

-2026.3.26学习笔记

## imuPreintegration.cpp

该文件有两个类，一个是IMUPreintegration，一个是TransformFusion。

### （一）IMUPreintegration

**简要概括：**

这个类完成了第k-1帧到第k帧之间的

1. subImu订阅IMU发出的原始数据，进入IMUPreintegration::imuHandler：

   ```c++
   subImu      = nh.subscribe<sensor_msgs::Imu>  (imuTopic,                   2000, &IMUPreintegration::imuHandler,      this, ros::TransportHints().tcpNoDelay());
   ```

   * 首先将IMU原始数据分别存入imuQueOpt队列和imuQueImu队列中，这两个队列各司其职：imuQueOpt队列用于在IMUPreintegration::odometryHandler计算第k-1帧到第k帧之间的预积分。imuQueImu队列用于第k帧位姿经过IMUPreintegration::odometryHandler的优化后（获得prevState_ 、prevBias_），在此基础上及时加上缓存在imuQueImu队列的之后的IMU数据的积分递推，保持IMU递推的最新性。

     ```c++
     imuQueOpt.push_back(thisImu);
     imuQueImu.push_back(thisImu);
     ```

   * 第k帧（当前帧）位姿经过IMUPreintegration::odometryHandler的优化后得到prevState_ 、 prevBias_ （在此处赋给prevStateOdom、prevBiasOdom），并且已经加上了缓存在imuQueImu队列的之后的IMU数据的积分递推，在此基础上加上刚来的最新的一个IMU数据的积分递推（放到imuIntegratorImu_ 预积分接口），作为前端增量里程计的高频位姿并发布（话题名为odomTopic+"_incremental"，代表Lidar在前端里程计（全局）坐标系（odom）下的位姿）。

     ```c++
     pubImuOdometry = nh.advertise<nav_msgs::Odometry> (odomTopic+"_incremental", 2000);
     ```

     ```c++
     // integrate this single imu message
     // 每来一个imu值就加入预积分状态中
     imuIntegratorImu_->integrateMeasurement(gtsam::Vector3(thisImu.linear_acceleration.x, thisImu.linear_acceleration.y, thisImu.linear_acceleration.z),
                                             gtsam::Vector3(thisImu.angular_velocity.x,    thisImu.angular_velocity.y,    thisImu.angular_velocity.z), dt);
     
     // predict odometry
     // 根据这个值预测最新的状态
     gtsam::NavState currentState = imuIntegratorImu_->predict(prevStateOdom, prevBiasOdom);
     ```

     ```c++
     pubImuOdometry.publish(odometry);       // 发布的是前端经过优化的Lidar在前端里程计全局坐标系(odom)下的经过预测后的高频位姿				                                // 注意：此处是lidar在 前端 经过优化的位姿 + IMU积分预测，不够全局最优。
                        								//与TransformFusion中,将接收到的lidar在 后端 经过优化后的位姿 + IMU积分预测 作为全局一致的高频位姿输出，不同。
     ```

2. subOdometry订阅地图优化节点scan2map产生的增量里程计，进入IMUPreintegration::odometryHandler：

   ```c++
   subOdometry = nh.subscribe<nav_msgs::Odometry>("lio_sam/mapping/odometry_incremental", 5,    &IMUPreintegration::odometryHandler, this, ros::TransportHints().tcpNoDelay());
   ```

   * 首先初始化系统（0. initialize system）。

     当首个地图优化节点的增量里程计位姿（lidarPose）到来时，将lidarPose转成imu在odom坐标系下的位姿，并作为先验位姿放到X(0)，作为强约束；

     初始化速度，将（0，0，0）作为先验速度放到V(0)，作为弱约束；

     初始化零偏，调用gtsam已经做好的结果（均为0）作为先验零偏放到B(0)，作为弱约束。

     然后对优化器进行更新，完成系统的初始化。

     然后将获得的初始零偏对两个预积分的接口imuIntegratorImu_ 和 imuIntegratorOpt_进行初始化。

     ```C++
     // 0. initialize system
     // 首先初始化系统
     // 首次优化：不是为了获得有意义的估计（先验因子已固定），而是为了 初始化优化器、建立数据结构、设置预积分器偏置，为后续的增量优化奠定基础。
     if (systemInitialized == false)
     {
         // 优化问题进行复位
         resetOptimization();
     
         // pop old IMU message
         // 将这个里程计消息之前的Imu信息全部扔掉
         while (!imuQueOpt.empty())
         {
             if (ROS_TIME(&imuQueOpt.front()) < currentCorrectionTime - delta_t)
             {
                 lastImuT_opt = ROS_TIME(&imuQueOpt.front());
                 imuQueOpt.pop_front();
             }
             else
                 break;
         }
         // initial pose
         // 将lidar在odom坐标系下的位姿变成imu在odom坐标系下的位姿
         prevPose_ = lidarPose.compose(lidar2Imu);   // compose是gtsam的成员函数，补偿位姿
         // 设置其初始位姿和置信度   priorPoseNoise（噪声）很小 -> 信息矩阵（权重）很大 -> 强约束
         gtsam::PriorFactor<gtsam::Pose3> priorPose(X(0), prevPose_, priorPoseNoise);    // （哪个位姿， 值， 置信度）
         // 约束加入到因子中
         graphFactors.add(priorPose);
         // initial velocity
         // 初始化速度，这里就直接赋0了   priorVelNoise（噪声）很大 -> 信息矩阵（权重）很小 -> 弱约束（此处几乎为0）
         prevVel_ = gtsam::Vector3(0, 0, 0);
         gtsam::PriorFactor<gtsam::Vector3> priorVel(V(0), prevVel_, priorVelNoise);
         // 将对速度的约束也加入到因子图中
         graphFactors.add(priorVel);
         // initial bias
         // 初始化零偏
         prevBias_ = gtsam::imuBias::ConstantBias();     // 直接调用gtsam已经做好的结果（均为0）
         gtsam::PriorFactor<gtsam::imuBias::ConstantBias> priorBias(B(0), prevBias_, priorBiasNoise);
         // 零偏加入到因子图中
         graphFactors.add(priorBias);
         // 以上把约束加入完毕，下面开始添加状态量
         // add values
         // 将两个状态量赋成初始值
         graphValues.insert(X(0), prevPose_);
         graphValues.insert(V(0), prevVel_);
         graphValues.insert(B(0), prevBias_);
         // optimize once
         // 约束和状态量更新进isam优化器
         optimizer.update(graphFactors, graphValues);
         // 进优化器之后保存约束和状态量的变量就清零
         graphFactors.resize(0);
         graphValues.clear();
         // 预积分的接口，使用初始零偏进行初始化
         imuIntegratorImu_->resetIntegrationAndSetBias(prevBias_);
         imuIntegratorOpt_->resetIntegrationAndSetBias(prevBias_);
     
         key = 1;
         systemInitialized = true;
         return;
     }
     ```

   * 做第k-1帧到第k帧之间的预积分（1. integrate imu data and optimize）。

     将imuQueOpt队列中小于当前lidar位姿的都取出来，放到imuIntegratorOpt_预积分接口中预积分，预积分完成后，作为第k-1帧和第k帧之间的预积分约束。

     ```c++
     // add imu factor to graph
     // 两帧间imu预积分完成之后，就将其转换成预积分约束
     const gtsam::PreintegratedImuMeasurements& preint_imu = dynamic_cast<const gtsam::PreintegratedImuMeasurements&>(*imuIntegratorOpt_);   // dynamic_cast 动态类型转换，转换成​​<>中的类型
     // 预积分约束对相邻两帧之间的位姿 速度 零偏形成约束
     gtsam::ImuFactor imu_factor(X(key - 1), V(key - 1), X(key), V(key), B(key - 1), preint_imu);
     // 加入因子图中
     graphFactors.add(imu_factor);
     ```

     再将常量作为第k-1帧和第k帧之间的零偏约束，要注意此处的协方差涉及到随机游走。

     ```c++
     // add imu bias between factor
     // 零偏的约束，两帧间零偏相差不会太大，因此使用常量约束
     graphFactors.add(gtsam::BetweenFactor<gtsam::imuBias::ConstantBias>(B(key - 1), B(key), gtsam::imuBias::ConstantBias(), // B(key) - B(key - 1) ≈ 0 期望相邻零偏之差为0
     gtsam::noiseModel::Diagonal::Sigmas(sqrt(imuIntegratorOpt_->deltaTij()) * noiseModelBetweenBias)));    // 随机游走（Random Walk）过程的​​不确定性（方差）与时间成正比​​： σ² ∝ Δt。
     // 而标准差是方差的平方根： σ ∝ √Δt
     // 因此，sqrt(deltaTij())将​​基础噪声​​按时间间隔的平方根进行缩放，得到一个
     // 符合随机游走模型的、物理上更合理的噪声值。时间间隔越长，允许零偏的变化就越大。
     ```

     将当前帧的lidarPose转到Imu的位姿后，作为第k帧的先验约束。

     ```c++
     // add pose factor
     gtsam::Pose3 curPose = lidarPose.compose(lidar2Imu);
     // lidar位姿转成imu在odom坐标系下的位姿，同时根据是否退化选择不同的置信度，作为这一帧的先验估计   注：此处为添加当前lidar_pose的先验约束，与论文（添加帧间约束）不同，但本质一样
     gtsam::PriorFactor<gtsam::Pose3> pose_factor(X(key), curPose, degenerate ? correctionNoise2 : correctionNoise);
     // 加入因子图中
     graphFactors.add(pose_factor);
     ```

     约束已添加完毕。

     然后根据上一时刻优化后的状态prevState_，结合预积分结果，对当前状态进行预测。将预测量作为第k帧的初始值。

     ```c++
     // 根据上一时刻的状态，结合预积分结果，对当前状态进行预测
     gtsam::NavState propState_ = imuIntegratorOpt_->predict(prevState_, prevBias_);
     // 预测量作为初始值插入因子图中
     graphValues.insert(X(key), propState_.pose());
     graphValues.insert(V(key), propState_.v());
     graphValues.insert(B(key), prevBias_);
     ```

     接下来就进行优化了，此处优化了2次。

     ```c++
     // optimize
     // 执行优化  update 2次
     optimizer.update(graphFactors, graphValues);
     optimizer.update();
     graphFactors.resize(0);
     graphValues.clear();
     ```

     获取优化后的当前状态作为当前帧第k帧的最佳估计。

     ```c++
     // 获取优化后的当前状态作为当前帧的最佳估计
     prevPose_  = result.at<gtsam::Pose3>(X(key));
     prevVel_   = result.at<gtsam::Vector3>(V(key));
     prevState_ = gtsam::NavState(prevPose_, prevVel_);
     prevBias_  = result.at<gtsam::imuBias::ConstantBias>(B(key));
     // Reset the optimization preintegration object.
     // 当前约束任务已完成，预积分约束复位，同时需要设置一下零偏作为下一次积分的先决条件
     imuIntegratorOpt_->resetIntegrationAndSetBias(prevBias_);
     ```

   * 优化之后，根据最新的imu状态进行传播（2. after optiization, re-propagate imu odometry preintegration）

     上面那步获得了当前帧第k帧的最佳估计，拿来这个时间戳。

     将缓存在imuQueImu队列的第k帧时间戳后的IMU数据，放到用于预测的预积分接口imuIntegratorImu_ 中进行预积分。imuIntegratorImu_在IMUPreintegration::imuHandler中会被用于预测，再加上当前帧第k帧的最佳估计，可以作为实时的高频里程计输出。所以这一步将缓存在imuQueImu队列中IMU数据积分，是为了保持实时性，使IMUPreintegration::imuHandler中的最新一个IMU数据是在这个基础上递推的，保证了高频里程计输出的实时性。

     ```c++
     imuIntegratorImu_// 2. after optiization, re-propagate imu odometry preintegration
     // 优化之后，根据最新的imu状态进行传播
     prevStateOdom = prevState_;
     prevBiasOdom  = prevBias_;
     // first pop imu message older than current correction data
     double lastImuQT = -1;
     // 首先把lidar帧之前的imu状态全部弹出去
     while (!imuQueImu.empty() && ROS_TIME(&imuQueImu.front()) < currentCorrectionTime - delta_t)
     {
         lastImuQT = ROS_TIME(&imuQueImu.front());
         imuQueImu.pop_front();
     }
     // repropogate
     // 如果有新于lidar状态时刻的imu
     if (!imuQueImu.empty())
     {
         // reset bias use the newly optimized bias
         // 这个预积分变量复位, 注意这个和第1步的imuIntegratorOpt_不一样，包括imuQueImu也和imuQueOpt不一样！
         imuIntegratorImu_->resetIntegrationAndSetBias(prevBiasOdom);
         // integrate imu message from the beginning of this optimization
         // 然后把剩下的imu状态重新积分
         for (int i = 0; i < (int)imuQueImu.size(); ++i)
         {
             sensor_msgs::Imu *thisImu = &imuQueImu[i];
             double imuTime = ROS_TIME(thisImu);
             double dt = (lastImuQT < 0) ? (1.0 / 500.0) :(imuTime - lastImuQT);
     
             imuIntegratorImu_->integrateMeasurement(gtsam::Vector3(thisImu->linear_acceleration.x, thisImu->linear_acceleration.y, thisImu->linear_acceleration.z),
                                                     gtsam::Vector3(thisImu->angular_velocity.x,    thisImu->angular_velocity.y,    thisImu->angular_velocity.z), dt);
             lastImuQT = imuTime;
             // 不将 imuQueImu 中已积分的数据弹出，是为了保留所有尚未被下一帧里程计消耗的 IMU 数据，
             // 使得预积分器始终可以从最新优化状态出发，连续积分所有后续 IMU 数据，从而准确预测，并发布前段预测后的高频里程计（在imuHandler中，每来一个新imu立马就积分和预测，发布高频里程计）
         }
     }
     ```

   ### （二）TransformFusion

   这个类，主要作用是获取Lidar Odometry，和`IMUPreintegration::imuHandler`中处理发出的IMU增量里程计，将Lidar Odometry的当前帧作为最优位姿（原本是map坐标系，但在这个类中会将map坐标系和odom坐标系对齐），在此基础上加上IMU增量里程计的IMU递推（odom坐标系），作为全局一致的高频位姿。

   上述涉及到了前后端全局坐标系的对齐。

   需要注意，构造函数中还涉及到了Lidar坐标系和baselink坐标系（车体坐标系）的对齐。从之前的代码中也不难发现，在LIO-SAM中通常把IMU坐标系变换Lidar坐标系，发布Lidar在odom坐标系中的位姿，所以会把Lidar坐标系看作车体坐标系，而不是IMU坐标系，这与直觉相反。所以既然是TransformFusion，此处便会考虑到Lidar和baselink之间的tf变换。

   ```c++
   // 如果lidar帧和baselink帧不是同一个坐标系
   // 通常baselink指车体系
   if(lidarFrame != baselinkFrame)
   {
       try // 尝试执行的代码（可能会抛出异常），如抛出异常立刻跳转到catch块
       {	
           // 查询一下Lidar和baselink之间的tf变换
           tfListener.waitForTransform(lidarFrame, baselinkFrame, ros::Time(0), ros::Duration(3.0));   // 阻塞当前线程，直到指定的坐标变换可用或超时，保证后续lookupTransform()调用时变换一定存在
           tfListener.lookupTransform(lidarFrame, baselinkFrame, ros::Time(0), lidar2Baselink);        // 将结果存储在lidar2Baselink中，如果失败会抛出tf::TransformException
       }
       catch (tf::TransformException ex)   // 如果发生指定类型的异常，执行这里的处理代码，处理异常而不是直接程序崩溃，提高健壮性
       {
           ROS_ERROR("%s",ex.what());
       }
   }
   ```

   1. `subLaserOdometry`订阅地图优化节点的全局最优位姿，注意话题是`"lio_sam/mapping/odometry"`，不是后面带有`_incremental`的增量里程计了，这与`IMUPreintegration::odometryHandler`有区别，进入`TransformFusion::lidarOdometryHandler`。

      ```c++
      subLaserOdometry = nh.subscribe<nav_msgs::Odometry>("lio_sam/mapping/odometry", 5, &TransformFusion::lidarOdometryHandler, this, ros::TransportHints().tcpNoDelay());
      ```

      在这个回调函数中，处理很简单，把odom格式转成affine格式，再获取时间戳。

      ```c++
      // 将全局位姿保存下来
      void lidarOdometryHandler(const nav_msgs::Odometry::ConstPtr& odomMsg)
      {
          std::lock_guard<std::mutex> lock(mtx);
      
          lidarOdomAffine = odom2affine(*odomMsg);
      
          lidarOdomTime = odomMsg->header.stamp.toSec();
      }
      ```

   2. `subImuOdometry`订阅预积分节点的增量位姿，即`IMUPreintegration::imuHandler`中处理发出的IMU增量里程计。

      ```c++
      subImuOdometry   = nh.subscribe<nav_msgs::Odometry>(odomTopic+"_incremental",   2000, &TransformFusion::imuOdometryHandler,   this, ros::TransportHints().tcpNoDelay());
      ```

      首先将odom坐标系对齐到map坐标系，要习惯LIO-SAM中的写作风格，`map_to_odom`指的是将odom坐标系变换到map坐标系，位姿的全局坐标系变成map坐标系了。

      ```c++
      // static tf
      static tf::TransformBroadcaster tfMap2Odom;
      static tf::Transform map_to_odom = tf::Transform(tf::createQuaternionFromRPY(0, 0, 0), tf::Vector3(0, 0, 0));
      // 发送静态tf，odom系（前端里程计、全局坐标系）和map系（后端、地图坐标系）将他们重合
      tfMap2Odom.sendTransform(tf::StampedTransform(map_to_odom, odomMsg->header.stamp, mapFrame, odometryFrame));
      ```

      将imu里程计结果`odomMsg`放到队列`imuOdomQueue`中，检查时间戳，弹出时间戳小于最新lidar里程计的imu里程计位姿。
      
      ```c++
      std::lock_guard<std::mutex> lock(mtx);
      // imu得到的里程计结果送入这个队列中
      imuOdomQueue.push_back(*odomMsg);   // 接收的是Lidar系在前端里程计全局坐标系(odom)下的经过预测后的高频位姿
      
      // get latest odometry (at current IMU stamp)
      // 如果没有收到lidar位姿就return
      if (lidarOdomTime == -1)
      	return;
      // 弹出时间戳小于最新lidar位姿时刻的imu里程计数据
      while (!imuOdomQueue.empty())
      {
          if (imuOdomQueue.front().header.stamp.toSec() <= lidarOdomTime)
          	imuOdomQueue.pop_front();
          else
              break;
      }
      ```
      
      计算队列里剩余的imu里程计的位姿增量，然后补偿到后端lidar里程计的位姿上去，得到了最新的预测的全局一致的高频位姿
      
      ```c++
      // 计算最新队列里imu里程计的增量
      Eigen::Affine3f imuOdomAffineFront = odom2affine(imuOdomQueue.front());
      Eigen::Affine3f imuOdomAffineBack = odom2affine(imuOdomQueue.back());
      Eigen::Affine3f imuOdomAffineIncre = imuOdomAffineFront.inverse() * imuOdomAffineBack;
      // 将前端里程计的IMU积分预测的增量补偿到后端lidar里程计的位姿上去，就得到了最新的预测的全局一致的位姿
      Eigen::Affine3f imuOdomAffineLast = lidarOdomAffine * imuOdomAffineIncre;
      ```
      
      后面就是把`imuOdomAffineLast`转成nav_msgs::Odometry、tf::Transform、nav_msgs::Path并发布，不再赘述。

