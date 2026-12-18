# Code Breakdown:
All of our matches can be found here: https://www.youtube.com/@1412EHypercharged/videos (Look for Push Back in the video title)

__No AI was used in the software development of this repository.__

## What is this for? 
This code is for the VEX V5 Robotics Competition Push Back challenge. In short, robots are in a two on two match trying to score blocks in four open ended tubes, or goals. There are three levels of goals. The two high goal (~16" above the ground) placed near the edges of the field stores 15 blocks and the middle goal and low goal (~8" and 1" respectively) is located at the center of the field and stores 7 blocks.

A comprehensive summary of the game can be found here: https://youtu.be/68NxYIAzbkY?si=I8WzIftBnzld2DBO

## Engineering Design Philosophy: 
In our team's engineering notebook, our engineering design process (EDP) can be described as: 
1. Identify the problem
2. Background Research
3. Brainstorm
4. Design
5. Build 
6. Test

These processes govern how creating software is handled. Unfortunately, there is little to no version control because this repository was imported rather than built. 

## Localization and Odometry: 
Odometry is a method of estimating a robot's position of the field by tracking it's movement over time. Localization is important because it allows the robot to determine it's position relative to its starting point on the field. 

The Robot's position is tracked through a combination of motor encoders and distance sensors. The robot's pose (x, y, theta) is tracked using Lemlib. 

With just the drivetrain motor encoders, these errors may emerge:
1. Wheel slippage
2. Sensor inaccuracy
3. Alignment error
4. Unexpected drift sideways

This is why we use MCL which combines the wheel odometry and distance readings to estimate a point by:
1. Calculating changes in position using odometry
2. Creating particles which represent noise
3. Weighing the particles
4. Resampling particles based on their weights
5. Estimate a new position
6. Updating the chassis pose using the estimated position

This helps eliminate most error while using minimal hardware (only four distance sensors)

## Autonomous routines:
