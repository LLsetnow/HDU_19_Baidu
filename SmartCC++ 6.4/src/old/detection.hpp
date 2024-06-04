// 学长代码 暂时不用
// 用include内的detection.hpp
#pragma region 旧版
#include "core/capture.hpp"
#include "core/common.hpp"
#include "core/display.hpp"
#include "core/preprocess.hpp"
#include <unistd.h>

#include <opencv2/opencv.hpp>
#include <opencv2/highgui.hpp>
#include <sys/stat.h>
#include <sys/types.h>
#include <time.h>
#include <iostream>
#include <vector>

using namespace cv;
using namespace std;

struct PredictResult {
  int type;
  float score;
  int x;
  int y;
  int width;
  int height;
};

static std::shared_ptr<SystemConfig> g_system_config = nullptr;
static std::shared_ptr<ModelConfig> g_model_config = nullptr;
static std::shared_ptr<PaddlePredictor> g_predictor = nullptr;

extern Mat img, img_tail_for_predict;

class Detection
{
  // 用于初始化
  public:
    
    struct predictlist predictmember;
   
    int step = 0;
    string class_name[8] = {"cone", "granary", "bridge", "tractor", "corn", "pig", "crosswalk", "bump"};
  
  // 目标检测预测
  public:
    Detection()
    {
      predictmember.size = 0; // 预测目标数量
      predictmember.type[50] = {-1}; // 预测类别
      predictmember.score[50] = {-1};
      predictmember.x_center[50] = {-1};
      predictmember.y_center[50] = {-1};     
    }

    static int predictorInit() 
    {
      std::vector<Place> valid_places({
          Place{TARGET(kFPGA), PRECISION(kFP16), DATALAYOUT(kNHWC)},
          Place{TARGET(kHost), PRECISION(kFloat)},
          Place{TARGET(kARM), PRECISION(kFloat)},
      });

      paddle::lite_api::CxxConfig config;

      if (g_model_config->is_combined_model) {
        config.set_model_file(g_model_config->model_file);
        config.set_param_file(g_model_config->params_file);
      } else {
        config.set_model_dir(g_model_config->model_params_dir);
      }

      config.set_valid_places(valid_places);

      g_predictor = paddle::lite_api::CreatePaddlePredictor(config);
      if (!g_predictor) {
        std::cout << "Error: CreatePaddlePredictor Failed." << std::endl;
        return -1;
      }
      std::cout << "Predictor Init Success !!!" << std::endl;
      return 0;
    };

    static std::vector<PredictResult> predict(cv::Mat inputFrame, std::shared_ptr<Timer> timer)
    {
      std::vector<PredictResult> predict_ret;

      auto input = g_predictor->GetInput(0);
      input->Resize(
          {1, 3, g_model_config->input_height, g_model_config->input_width});

      if (g_system_config->use_fpga_preprocess) {
        auto *in_data = input->mutable_data<uint16_t>();
        fpga_preprocess(inputFrame, *g_model_config, input);
      } else {
        auto *in_data = input->mutable_data<float>();
        cpu_preprocess(inputFrame, *g_model_config, in_data);
      }

      if (g_model_config->is_yolo) {
        auto img_shape = g_predictor->GetInput(1);
        img_shape->Resize({1, 2});
        auto *img_shape_data = img_shape->mutable_data<int32_t>();
        img_shape_data[0] = inputFrame.rows;
        img_shape_data[1] = inputFrame.cols;
      }

      static bool is_first_run = true;
      if (is_first_run) {
        g_predictor->Run();
        is_first_run = false;
      } else {
        timer->Continue();
        g_predictor->Run();
        timer->Pause();
      }

      auto output = g_predictor->GetOutput(0);
      float *result_data = output->mutable_data<float>();
      int size = output->shape()[0];

      for (int i = 0; i < size; i++) {
        float *data = result_data + i * 6;
        float score = data[1];
        if (score < g_model_config->threshold) {
          continue;
        }
        PredictResult r;
        r.type = (int)data[0];
        r.score = score;
        if (g_model_config->is_yolo) {
          r.x = data[2];
          r.y = data[3];
          r.width = data[4] - r.x;
          r.height = data[5] - r.y;
        } else {
          r.x = data[2] * inputFrame.cols;
          r.y = data[3] * inputFrame.rows;
          r.width = data[4] * inputFrame.cols - r.x;
          r.height = data[5] * inputFrame.rows - r.y;
        }
        predict_ret.push_back(r);
      }

      return predict_ret;
    };

    void printResults(FrameWrapper &frame_wraper, std::vector<PredictResult> results) 
    {
      predictmember.size = 0;
      predictmember.size = results.size();
      cout << "size:" << predictmember.size << endl;
      for (int i = 0; i < results.size(); ++i) 
      {
        PredictResult r = results[i];
        printf("[PredictorLog]-Ch[%d] ", frame_wraper.channel);
        predictmember.type[i] = r.type;
        predictmember.score[i] = r.score;
       
        predictmember.x_center[i] = 186 - ((r.x + r.width / 2) * 186) / 320;
        predictmember.y_center[i] = 70 - ((r.y + r.height / 2) * 70) / 240;
        std::cout << "index:" << r.type << ",score:" << r.score << " loc:";
        std::cout << r.x << "," << r.y << "," << r.width << "," << r.height << "," 
                  << predictmember.x_center[i] << "," << predictmember.y_center[i] << " label:" << class_name[r.type]
                  << std::endl;
      }
    };

    void boundaryCorrection(PredictResult &r, int width_range, int height_range) 
    {
      #define MARGIN_PIXELS (2)
      r.width = (r.width > (width_range - r.x - MARGIN_PIXELS))
                    ? (width_range - r.x - MARGIN_PIXELS)
                    : r.width;
      r.height = (r.height > (height_range - r.y - MARGIN_PIXELS))
                    ? (height_range - r.y - MARGIN_PIXELS)
                    : r.height;
                    
      r.x = (r.x < MARGIN_PIXELS) ? MARGIN_PIXELS : r.x;
      r.y = (r.y < MARGIN_PIXELS) ? MARGIN_PIXELS : r.y;
    };

    void drawResults(cv::Mat &inputFrame, std::vector<PredictResult> &results) 
    {
      for (int i = 0; i < results.size(); ++i) {
        PredictResult r = results[i];
        boundaryCorrection(r, inputFrame.cols, inputFrame.rows);
        if (r.type >= 0 && r.type < g_model_config->labels.size()) {
          cv::Point origin(r.x, r.y);
          std::string label_name = g_model_config->labels[r.type];
          std::string label_score = std::to_string((int)(r.score*100));
          std::string label_id = label_name + " " + label_score + "%" + std::to_string(predictmember.x_center[i]) + "," + std::to_string(predictmember.y_center[i]);
          cv::putText(inputFrame, label_id, origin, cv::FONT_HERSHEY_PLAIN, 1,
                      cv::Scalar(0, 255, 0, 255), 1);                    
        }
        cv::Rect rect(r.x, r.y, r.width, r.height);
        cv::rectangle(inputFrame, rect, Scalar(0, 0, 224), 2);
      }
    };

    void detection_init()
    {
      int ret = 0;
      std::string system_config_path;
      std::string model_config_path;

      system_config_path = "../src/image.json";

      std::cout << "SystemConfig Path:" << system_config_path << std::endl;
      g_system_config = make_shared<SystemConfig>(system_config_path);

      model_config_path = g_system_config->model_config_path;
      std::cout << "ModelConfig Path:" << model_config_path << "\n";
      g_model_config = make_shared<ModelConfig>(g_system_config->model_config_path);

      Display display("PaddleLiteDetectionDemo");
      if ((g_system_config->display_enable) &&
          (g_system_config->input_type != "image")) {
        ret = display.start();
        if (ret != 0) {
          std::cout << "Error!!! create display failed,check monitor cable.\n";
          exit(-1);
        }
      }

      ret = predictorInit();
      if (ret != 0) {
        std::cout << "Error!!! predictor init failed .\n";
        exit(-1);
      }
    }

    void detection_use()
    {
      
      while(true)
      {
        step++;
          std::shared_ptr<CaptureInterface> capture = nullptr;
          capture = createCapture(g_system_config->input_type, g_system_config->input_path);
          if (capture == nullptr) 
          {
            exit(-1);
          }

          Display display("PaddleLiteDetectionDemo");
          std::vector<PredictResult> predict_results;
          std::shared_ptr<Timer> timer = make_shared<Timer>("Predict", 100);
          while (true) 
          {
            FrameWrapper frame_wraper = capture->getFrame();
            unique_lock<mutex> lock1(mtx1); // 加锁保护frame变量
            //if (!ready) cond.wait(lock); // 等待信号
            frame2 = frame1.clone(); // 读取图像
            frame_wraper.frame = frame2.clone();
            cout << "图像数据共享中" << endl ;
            cout <<step << endl ;
            //ready = false; // 标识已经读取当前帧图像
            lock1.unlock(); // 解锁
            cond.notify_one(); // 发送信号

            
            predict_results = predict(frame_wraper.frame, timer);
            if (g_system_config->predict_log_enable) {
              printResults(frame_wraper, predict_results);
            }
            drawResults(frame_wraper.frame, predict_results);
            if ((g_system_config->display_enable) &&
                ((capture->getType() != "image"))) {
              display.putFrame(frame_wraper);
            } else if (capture->getType() == "image") {
              char Path[100];

              if(predict_photo_flag)//保存预测图
              {
                sprintf(Path,"../photo/photo_predict/%d.jpg",step);
                cv::imwrite(Path, frame_wraper.frame);                
              }
              
              break;
            }
            if (g_system_config->predict_time_log_enable) {
              timer->printAverageRunTime();
            }
          }
          if ((g_system_config->display_enable) &&
              (g_system_config->input_type != "image")) {
            display.stop();
          }
          capture->stop(); 
          unique_lock<mutex> lock2(mtx2); 
          predictmember_tran = predictmember ;
          cout << "模型结果传递中" <<predictmember.type[0]  << predictmember_tran.type[0] <<  endl ;
          lock2.unlock(); // 解锁
          cond.notify_one(); // 发送信号
      }
           
    };











  //   void detection_use()
  //   {
  //       step++;
  //         std::shared_ptr<CaptureInterface> capture = nullptr;
  //         capture = createCapture(g_system_config->input_type, g_system_config->input_path);
  //         if (capture == nullptr) 
  //         {
  //           exit(-1);
  //         }

  //         Display display("PaddleLiteDetectionDemo");
  //         std::vector<PredictResult> predict_results;
  //         std::shared_ptr<Timer> timer = make_shared<Timer>("Predict", 100);
  //         while (true) 
  //         {
  //           FrameWrapper frame_wraper = capture->getFrame();
  //           frame_wraper.frame = img.clone();
  //           cout << "图像数据共享中" << endl ;
  //           cout <<step << endl ;
  //           predict_results = predict(frame_wraper.frame, timer);
  //           if (g_system_config->predict_log_enable) {
  //             printResults(frame_wraper, predict_results);
  //           }
  //           drawResults(frame_wraper.frame, predict_results);
  //           if ((g_system_config->display_enable) &&
  //               ((capture->getType() != "image"))) {
  //             display.putFrame(frame_wraper);
  //           } else if (capture->getType() == "image") {
  //             char Path[100];
  //             sprintf(Path,"../photo/photo_predict/%d.jpg",step);
  //             cv::imwrite(Path, frame_wraper.frame);
  //             break;
  //           }
  //           if (g_system_config->predict_time_log_enable) {
  //             timer->printAverageRunTime();
  //           }
  //         }
  //         if ((g_system_config->display_enable) &&
  //             (g_system_config->input_type != "image")) {
  //           display.stop();
  //         }
  //         capture->stop();         
  // };

 };


