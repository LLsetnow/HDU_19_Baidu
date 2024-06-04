#pragma once

#include "predictor_api.h"
#include <onnxruntime_cxx_api.h>
#include <sys/time.h>
#include <cstdio>
#include <functional>
#include <string>
#include <fstream>
#include <iostream>
#include <algorithm>
#include <vector>
#include <chrono>
#include <unordered_map>
#include <cstdlib>
#include <memory>
#include <stdlib.h>
#include "common.hpp"
#include "ImageProcess.hpp"

/**
 * @brief 目标检测结果
 *
 */

class Detection
{
public:
    struct predictlist predictmember;
    
    std::vector<PredictResult> results; // AI推理结果
    int steps_module = 0;               // 模型处理帧计数
    long preTime;                       // 时间检测

    // 置信度阈值(默认值, 会被json覆盖)
    std::unordered_map<std::string, float> thresholds = {
        {"bomb", 0.18f},
        {"bridge", 0.21f},
        {"safety", 0.42f},
        {"cone", 0.37f},
        {"crosswalk", 0.22f},
        {"danger", 0.30f},
        {"evil", 0.35f},
        {"block", 0.18f},
        {"patient", 0.35f},
        {"prop", 0.49f},
        {"spy", 0.17f},
        {"thief", 0.23f},
        {"tumble", 0.43f}};


    Detection(const std::string pathModel) // 初始化
    {
        predictmember.size = 0; // 预测目标数量
        predictmember.type[50] = {-1}; // 预测类别
        predictmember.score[50] = {-1};
        predictmember.x_center[50] = {-1};
        predictmember.y_center[50] = {-1};  
        cout << "predictmember已初始化" << endl;    
        
        // 模型初始化
        this->predictor_nna_ = std::make_shared<PPNCPredictor>("../src/config/config_ppncnna.json");
        this->predictor_nms_ = std::make_shared<PPNCPredictor>("../src/config/config_ppncnms.json");
        this->onnx_env_ = Ort::Env(OrtLoggingLevel::ORT_LOGGING_LEVEL_WARNING, "test");
        Ort::SessionOptions session_options;
        session_options.SetIntraOpNumThreads(4);
        session_options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_EXTENDED);
        std::string onnx_model = pathModel + "/post.onnx";
        this->predictor_onnx_ = std::make_shared<Ort::Session>(this->onnx_env_, onnx_model.c_str(), session_options);

        // ONNX模型加载
        this->onnx_input_names_.first.push_back("im_shape");
        this->onnx_input_names_.first.push_back("scale_factor");
        std::string io_paddle = pathModel + "/io_paddle.json";
        // read io_paddle
        std::ifstream ifs(io_paddle);
        nlohmann::json j;
        ifs >> j;
        ifs.close();
        for (size_t i = 0; i < j.size(); ++i)
        {
            if (j[i]["type"] == "OUTPUT")
            {
                assert(j[i]["shape"].size() == 4);
                this->onnx_input_names_.first.push_back(j[i]["name"]);
            }
            if (j[i]["type"] == "post_out")
            {
                this->onnx_out_names_.first.push_back(j[i]["name"]);
            }
        }

        for (auto &s : this->onnx_input_names_.first)
        {
            this->onnx_input_names_.second.push_back(s.c_str());
        }

        for (auto &s : this->onnx_out_names_.first)
        {
            this->onnx_out_names_.second.push_back(s.c_str());
        }
        buildNms(pathModel); // 编译生成.so文件

        this->predictor_nna_->load();
        this->predictor_nms_->load();

        // 模型标签加载
        std::string pathLabels = pathModel + "/label_list.txt";
        labels.clear();
        std::ifstream file(pathLabels);
        if (file.is_open())
        {
            std::string line;
            while (getline(file, line))
            {
                labels.push_back(line);
            }
            file.close();
        }
        else
        {
            std::cout << "Open Lable File failed: " << pathLabels << std::endl;
        }
        cout << "detection初始化成功" << endl;
    };


    void printResults(std::vector<PredictResult> results) 
    {
      predictmember.size = 0;
      predictmember.size = results.size();
      cout << "results.size:" << predictmember.size << endl;
      for (int i = 0; i < results.size(); ++i) 
      {
        PredictResult r = results[i];
        predictmember.type[i] = r.type;
        predictmember.score[i] = r.score;
       
        predictmember.x_center[i] = 186 - ((r.x + r.width / 2) * 186) / 320;
        predictmember.y_center[i] = 70 - ((r.y + r.height / 2) * 70) / 240;
      }
    };

    void inference() // AI模型推理
    {
        while (true)
        {
            //preTime = chrono::duration_cast<chrono::milliseconds>(chrono::system_clock::now().time_since_epoch()).count();
            steps_module++;//模型线程步长+1

            /************************************传递图像**********************************/
            unique_lock<mutex> lock1(mtx1);
            _Frame1 = _Frame.clone();
            cout << "图像数据共享中" << endl ;
            lock1.unlock();
            cond.notify_one();
            /************************************传递图像**********************************/



            /************************************模型推理**********************************/
            auto feeds = preprocess(_Frame1, {320, 320}); // 图像前处理
            run(*feeds);                                  // 模型推理
            render();                                     // 后处理
            /************************************模型推理**********************************/



            /************************************结果传递**********************************/
            printResults(results);
            unique_lock<mutex> lock2(mtx2); 
            predictmember_tran = predictmember;
            cout << "模型结果传递中" <<predictmember.type[0]  << "  " << predictmember_tran.type[0] <<  endl ;
            lock2.unlock(); // 解锁
            cond.notify_one(); // 发送信号
            /************************************结果传递**********************************/



            /************************************图像绘制AI结果**********************************/
            if(BBoxImage_SaveFlag == 1)
            {
                drawBox(_Frame1);                                   
                savePicture(_Frame1, "../photo/model_photo/");
            }
            /************************************图像绘制AI结果**********************************/
           


            /************************************计算帧率**********************************/
            // auto startTime = chrono::duration_cast<chrono::milliseconds>(
            //         chrono::system_clock::now().time_since_epoch())
            //         .count();
            // printf(">> FrameTime: %ldms | %.2ffps \n", startTime - preTime,
            //         1000.0 / (startTime - preTime));
            /************************************计算帧率**********************************/     
        }
    }

    void buildNms(const std::string &model_dir) // 用于编译NMS相关代码生成.so文件
    {
        std::string model_file = model_dir + "/nms.tar";
        std::string untar_cmd = "tar -xf " + model_file + " -C . --no-same-owner";
        std::string final_file = model_file + ".so";
        std::string cc_cmd = "g++ -shared -fPIC -o " + final_file + " lib0.o devc.o";
        int sys_status = 0;

        sys_status = system(untar_cmd.c_str());
        if (sys_status)
        {
            std::cout << "Error: cannot untar file " << model_file << std::endl;
            exit(-1);
        }

        // create shared
        sys_status = system(cc_cmd.c_str());
        if (sys_status)
        {
            std::cout << "Error: compile for " << model_file << std::endl;
            exit(-1);
        }
        std::cout << "compile done." << std::endl;
    }
    void transposeAndCopyToTensor(const Mat &src, NDTensor &dst)
    {
        Mat channels[3];
        split(src, channels);
        int offset = src.rows * src.cols;
        auto start = dst.value();
        for (int i = 0; i < 3; ++i)
        {
            std::memcpy(start + i * offset, channels[i].data,
                        offset * sizeof(float));
        }
    }
    std::shared_ptr<std::unordered_map<std::string, NDTensor>> preprocess(
        cv::Mat frame,
        const std::vector<int64_t> &input_size)
    {
        cv::Mat x;
        NDTensor scale_factor({1, 2}), img({1, 3, input_size[0], input_size[1]});
        scale_factor.value()[0] = static_cast<float>(input_size[0]) / frame.size[0];
        scale_factor.value()[1] = static_cast<float>(input_size[1]) / frame.size[1];
        NDTensor im_shape({1, 2});
        im_shape.value()[0] = input_size[0];
        im_shape.value()[1] = input_size[1];
        cv::cvtColor(frame, x, cv::COLOR_BGR2RGB);
        cv::resize(x, x, cv::Size(input_size[0], input_size[1]), 0, 0, 2);
        x.convertTo(x, CV_32FC3);
        x *= 1 / 255.0;
        cv::subtract(x, cv::Scalar(0.485, 0.456, 0.406), x);
        cv::multiply(x, cv::Scalar(1 / 0.229, 1 / 0.224, 1 / 0.225), x);
        transposeAndCopyToTensor(x, img);

        std::unordered_map<std::string, NDTensor> ret = {
            {"image", img}, {"im_shape", im_shape}, {"scale_factor", scale_factor}};

        return std::make_shared<std::unordered_map<std::string, NDTensor>>(ret);
    }

    void run(const std::unordered_map<std::string, NDTensor> &feeds) // 执行模型的推理过程
    {
        auto &image = feeds.at("image");
        this->predictor_nna_->set_inputs({{"image", image}});

        // ppnc_nna run
        this->predictor_nna_->run();

        auto memory_info = Ort::MemoryInfo::CreateCpu(OrtDeviceAllocator, OrtMemTypeCPU);
        std::vector<Ort::Value> input_tensors;
        NDTensor im_shape = feeds.at("im_shape");
        NDTensor scale_factor = feeds.at("scale_factor");

        int numel = std::accumulate(im_shape.shape.begin(), im_shape.shape.end(), 1, std::multiplies<>());
        input_tensors.push_back(Ort::Value::CreateTensor<float>(
            memory_info,
            im_shape.value(),
            numel,
            im_shape.shape.data(),
            im_shape.shape.size()));
        numel = std::accumulate(scale_factor.shape.begin(), scale_factor.shape.end(), 1, std::multiplies<>());
        input_tensors.push_back(Ort::Value::CreateTensor<float>(
            memory_info,
            scale_factor.value(),
            numel,
            scale_factor.shape.data(),
            scale_factor.shape.size()));

        for (size_t i = 2; i < this->onnx_input_names_.second.size(); ++i)
        {
            const NDTensor &t = this->predictor_nna_->get_output(i - 2);
            numel = std::accumulate(t.shape.begin(), t.shape.end(), 1, std::multiplies<>());
            input_tensors.push_back(Ort::Value::CreateTensor<float>(
                memory_info, t.value(), numel, t.shape.data(), t.shape.size()));
        }

        Ort::RunOptions run_options;
        auto onnx_out = this->predictor_onnx_->Run(
            run_options,
            this->onnx_input_names_.second.data(),
            input_tensors.data(),
            input_tensors.size(),
            this->onnx_out_names_.second.data(),
            this->onnx_out_names_.second.size());

        auto *data0 = onnx_out[0].GetTensorData<float>();
        auto *data1 = onnx_out[1].GetTensorData<float>();
        auto output_shape0 = onnx_out[0].GetTensorTypeAndShapeInfo().GetShape();
        auto output_shape1 = onnx_out[1].GetTensorTypeAndShapeInfo().GetShape();

        int32_t cls_num, num, box_point;
        // bbox
        num = output_shape0[1];
        box_point = output_shape0[2];
        cls_num = output_shape1[1];

        NDTensor bboxes({1, num, box_point});
        NDTensor scores({1, cls_num, num});

        std::memcpy(bboxes.value(), data0, num * box_point * sizeof(float));
        std::memcpy(scores.value(), data1, cls_num * num * sizeof(float));

        // ppnc_nms run
        this->predictor_nms_->set_inputs({{"bboxes", bboxes}, {"scores", scores}});
        this->predictor_nms_->run();
    }
    NDTensor get_output(int index)
    {
        return this->predictor_nms_->get_output(index);
    }

    void render() // 将模型输出结果转化为x,y,width,height
    {
        NDTensor res = get_output(0);
        auto data = res.value();
        auto prod = std::accumulate(res.shape.begin(), res.shape.end(), 1,
                                    std::multiplies<int64_t>());

        results.clear();
        PredictResult result;
        for (int i = 0; i < prod; i += 6)
        {
            result.type = data[i];
            result.score = data[i + 1];

            // turnning....
            if (result.type < labels.size())
                result.label = labels[result.type];

            if (result.score < thresholds[result.label]) // 阈值
            {
                continue;
            }

            result.x = data[i + 2];
            result.y = data[i + 3];
            result.width = data[i + 4] - data[i + 2];
            result.height = data[i + 5] - data[i + 3];

            // 筛选不符合的条件
            if (result.y > 170 || 
                (result.type == LABEL_CONE && result.width * result.height > 2000) ||
                (result.type == LABEL_BOMB && ((result.x > 80 && result.x < 200) || result.width < result.height))
                )
            {
                continue;
            }

            results.push_back(result);
        }
    }

    void drawBox(Mat &img) // 图像 img 上为检测到的每个对象绘制边界框和标签
    {
        for (int i = 0; i < results.size(); i++)
        {
            PredictResult result = results[i];

            auto score = std::to_string(result.score);
            int pointY = result.y - 20;
            if (pointY < 0)
                pointY = 0;
            // cv::Rect rectText(result.x, pointY, result.width, 20);
            // cv::rectangle(img, rectText, getCvcolor(result.type), -1);
            std::string label_name = result.label + " [" + score.substr(0, score.find(".") + 3) + "]";
            cv::Rect rect(result.x, result.y, result.width, result.height);
            cv::rectangle(img, rect, getCvcolor(result.type), 1);
            cv::putText(img, label_name, Point(result.x, result.y + 10), cv::FONT_HERSHEY_PLAIN, 1, cv::Scalar(0, 0, 254), 1);
        }
    }

    // opencv 色彩
    cv::Scalar getCvcolor(int index)
    {
        switch (index)
        {
        case 0:
            return cv::Scalar(0, 255, 0); // 绿
            break;
        case 1:
            return cv::Scalar(255, 255, 0); // 天空蓝
            break;
        case 2:
            return cv::Scalar(0, 0, 255); // 大红
            break;
        case 3:
            return cv::Scalar(0, 250, 250); // 大黄
            break;
        case 4:
            return cv::Scalar(250, 0, 250); // 粉色
            break;
        case 5:
            return cv::Scalar(0, 102, 255); // 橙黄
            break;
        case 6:
            return cv::Scalar(255, 0, 0); // 深蓝
            break;
        case 7:
            return cv::Scalar(255, 255, 255); // 大白
            break;
        case 8:
            return cv::Scalar(247, 43, 113); // 粉红色调
            break;
        case 9:
            return cv::Scalar(40, 241, 245); // 浅蓝/天蓝色调
            break;
        case 10:
            return cv::Scalar(237, 226, 19); // 淡黄色调
            break;
        case 11:
            return cv::Scalar(245, 117, 233); // 淡紫色调
            break;
        case 12:
            return cv::Scalar(55, 13, 19); //  深褐色/深红色
            break;
        case 13:
            return cv::Scalar(255, 255, 255);
            break;
        case 14:
            return cv::Scalar(237, 226, 19);
            break;
        case 15:
            return cv::Scalar(0, 255, 0);
            break;
        default:
            return cv::Scalar(255, 0, 0);
            break;
        }
    }

private:
    std::vector<std::string> labels;
    // onnx info
    std::pair<std::vector<std::string>, std::vector<const char *>> onnx_input_names_;
    std::pair<std::vector<std::string>, std::vector<const char *>> onnx_out_names_;
    Ort::Env onnx_env_;
    // predictor
    std::shared_ptr<PPNCPredictor> predictor_nna_;
    std::shared_ptr<PPNCPredictor> predictor_nms_;
    std::shared_ptr<Ort::Session> predictor_onnx_;
};
