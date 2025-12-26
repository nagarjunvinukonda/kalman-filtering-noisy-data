Project(Kalman Filter)

#Build
* download the zip file and unzip it
* create a build folder:
`mkdir build`
`cd build`
`cmake ..`
`make`

#Run the cpp
* call the executable followed by cam_dat1, cam_dat2, radar_data2 along with their paths
`./solution PATH_TO_CAM1_DATA/cam_data1.txt PATH_TO_CAM2_DATA/cam_data2.txt PATH_TO_RADAR_DATA/rad_data2.txt` 

#Result:
* You will find Mean Squared Error Task1 & Mean Squared Error Task2.
* The noisy_camera_data.csv for cam1 and task1_data.csv for error difference in task1 and task2_data.csv for error difference in task2 in build folder.
* Open csv and plot the graphs


## Task:
I built a kalamn filter which predicts the noise based on the "initialState, initialerror, processNoise, measurementNoise" values. Tune these values to get close to the ground truth.
Plots: My linux system have some broken packages issues, which is making me unable to use pbplots, matplotlibs, gnuplots + boost, etc.. Hence, csv files are being utilized for plotting. 

## My review:
Overall, the test is intriguing and challenging. I will be looking forward showcase this project and calrify few more queries on kalman filter building and plotting that I have. Thank you for this oppertunity.

Regards,
Nagarjun
