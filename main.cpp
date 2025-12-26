#include <iostream>
#include <vector>
#include <Eigen/Core>
#include <Eigen/Dense>
#include <fstream>
#include <random>
#include <limits>
#include <cmath>
#include <algorithm>
#include <cfloat>

using namespace std;

struct Data
{
    long int timestamp;
    double pos;
};

class KalmanFilter {
public:
    KalmanFilter(double initialState, double initialError,double pn, double mn)
        : state(Eigen::MatrixXd::Constant(1, 1, initialState)),
        error(Eigen::MatrixXd::Constant(1, 1, initialError)),
        processNoise(pn),
        measurementNoise(mn) {
        // Initialize matrices
        F = Eigen::MatrixXd::Identity(1, 1);
        H = Eigen::MatrixXd::Identity(1, 1);
        Q = Eigen::MatrixXd::Identity(1, 1) * processNoise;
        R = Eigen::MatrixXd::Identity(1, 1) * measurementNoise;
    }

    double predict() {
        state = F * state;
        error = F * error * F.transpose() + Q;
        return state(0);
    }

    double update(double measurementValue) {
        Eigen::MatrixXd measurement(1, 1);
        measurement << measurementValue;
        Eigen::MatrixXd innovation = measurement - H * state;

        Eigen::MatrixXd innovationCovariance = H * error * H.transpose() + R;
        Eigen::MatrixXd kalmanGain = error * H.transpose() * innovationCovariance.inverse();

        state = state + kalmanGain * innovation;
        error = (Eigen::MatrixXd::Identity(1, 1) - kalmanGain * H) * error;

        return state(0);
    }

private:
    Eigen::MatrixXd F; // State transition matrix
    Eigen::MatrixXd H; // Measurement matrix
    Eigen::MatrixXd Q; // Process noise covariance matrix
    Eigen::MatrixXd R; // Measurement noise covariance matrix

    Eigen::MatrixXd state;      // Current state
    Eigen::MatrixXd error;      // Current error covariance
    double processNoise;   // Process noise standard deviation
    double measurementNoise; // Measurement noise standard deviation
};

vector<Data> addNoise(vector<Data>cameraData){

    vector<Data>noiseData;
    // Add Gaussian noise to camera measurements
    std::default_random_engine generator;
    std::normal_distribution<double> distribution(1.0, 1.0);  // Mean 0.0, Standard deviation 1.0
    Eigen::MatrixXd noise(cameraData.size(), 1);
    for (int i = 0; i < cameraData.size(); ++i) {
        noise(i, 0) = distribution(generator);
    }

    Eigen::MatrixXd measurements(cameraData.size(), 1);
    for (int i = 0; i < cameraData.size(); ++i) {
        measurements(i, 0) = cameraData[i].pos;
    }
    Eigen::MatrixXd noisyMeasurements = measurements + noise;

    // for (int i = 0; i < cameraData.size(); ++i) {
    //     std::cout<< cameraData[i].timestamp << "," << noisyMeasurements(i, 0) << std::endl;
    // }

    for(int i = 0; i < cameraData.size(); ++i) {
        Data d;
        d.timestamp =cameraData[i].timestamp;
        d.pos = noisyMeasurements(i, 0);
        noiseData.push_back(d);
    }

    // Write noisy camera data to file
    std::ofstream outputFile("noisy_camera_data.csv");
    for (int i = 0; i < cameraData.size(); ++i) {
        outputFile << cameraData[i].timestamp << "," << noisyMeasurements(i, 0) << std::endl;
    }
    outputFile.close();

    return noiseData;
}


vector<Data>readTxtfile(string filePath){
    std::string line;
    std::vector<Data> data;
    fstream file (filePath, ios::in);
	if(file.is_open()){
        while (std::getline(file, line)) {
            std::stringstream lineStream(line);
            std::string cell;
            Data d;
            // Read the long int value for the timestamp
            if (std::getline(lineStream, cell, ',')) {
                d.timestamp = std::stoul(cell);
            }
            // Read the double values for pos
            if (std::getline(lineStream, cell, ',')) {
                d.pos = std::stod(cell);
            }
            data.push_back(d);
        }
    }
    else{
		cout<<"Could not open the file\n";
    }
    file.close();
    return data;
}

void printData(vector<Data>data){
    for(int i=0;i<data.size();i++){
        std::cout<<data[i].timestamp<<" "<<data[i].pos<<std::endl;
    }
}

int main(int argc, char** argv){

    if (argc != 4)
    {
        std::cout << "Error: requires all three data files path!" << std::endl;        
        return -1;
    }

    std::string cam1_file = argv[1];
    std::string cam2_file = argv[2];
    std::string radar_file = argv[3];

    vector<Data>cam1_data = readTxtfile(cam1_file);
    vector<Data>cam2_data = readTxtfile(cam2_file);
    vector<Data>radar_data = readTxtfile(radar_file);

    if(cam1_data.size()==0||cam2_data.size()==0||radar_data.size()==0){
        std::cout << "Error: The data is empty!" << std::endl;        
        return -1;
    }

    // ***************    Task1 *********************************
    vector<Data>noiseData = addNoise(cam1_data);
    // printData(noiseData);

    // KalmanFiltering initialState, initialerror, processNoise, measurementNoise
    KalmanFilter kalmanFilter(20.0,50.0,0.8,1.0); //2,30,0.4,1.0
    std::vector<Data> filteredData;
    for (const auto& data : noiseData) {
        Data d;
        double predictedValue = kalmanFilter.predict();
        double updatedValue = kalmanFilter.update(data.pos);
        d.timestamp = data.timestamp;
        d.pos = updatedValue;
        filteredData.push_back(d);
    }

    // Calculate mean squared error
    double mse = 0.0;
    vector<double>error_cont1;
    std::cout.precision(std::numeric_limits< double >::max_digits10); 
    for (size_t i = 0; i < cam1_data.size(); i++) {
        double error = filteredData[i].pos - cam1_data[i].pos;
        error_cont1.push_back(error);
        // std::cout<<"error: "<< error_cont1[i]<<std::endl;
        mse += error * error;
    }
    mse /= cam1_data.size();

    std::cout << "Mean Squared Error Task1: " << mse << std::endl;

    // ************************  Task2 ***************************
    // KalmanFiltering initialState, initialerror, processNoise, measurementNoise
    KalmanFilter kf(20.0, 70.0, 20.0, 300.0); // 20,70,20,300
    std::vector<Data> filteredData2;
    size_t radarIdx = 0;
    double mse2 =0.0;
    vector<double>error_cont2;
    for (const auto& data : cam2_data) {
        Data d;
        double predictedValue = kf.predict();
        double updatedValue = kf.update(data.pos);
        d.timestamp = data.timestamp;
        d.pos = updatedValue;
        filteredData2.push_back(d);

        // Find the closest previous radar data
        while (radarIdx +1 < radar_data.size() && radar_data[radarIdx+1].timestamp <= data.timestamp) {
            radarIdx++;
        }

        // Calculate the MSE
        double groundTruth = radar_data[radarIdx].pos;
        double error = updatedValue - groundTruth;
        error_cont2.push_back(error);
        mse2 += error*error;
        // std::cout << "Timestamp: " << data.timestamp << ", Error: " << error << std::endl;
    }
    mse2=mse2/cam2_data.size();
    std::cout << "Mean Squared Error Task2: " << mse2 << std::endl;

    // Write noisy camera data to file
    std::ofstream outputFile("task1_data.csv");
    for (int i = 0; i < error_cont1.size(); ++i) {
        outputFile << error_cont1[i]<< std::endl;
    }
    outputFile.close();
    std::ofstream outputFile2("task2_data.csv");
    for (int i = 0; i < error_cont2.size(); ++i) {
        outputFile2 << error_cont2[i]<< std::endl;
    }
    outputFile2.close();

    return 0;
}