# Elon_RISE_Robotics
Hi! My name is William Corkey and I've been working with Elon's RISE (Robotics and Intelligent Systems Engineering) Lab to use the BCN3D robotic arm for advanced robotic manipulation applications.
Upon starting this build, I found many flaws with the printing (likely just printer differences) and therefore assembling of the arm. I began making minor changes, and that quickly evolved into
more and more work being done to update and learn about robotic manipulation. I have compiled everything I have done with this project, and I hope this provides a good walk through of how to use this repository. As previously mentioned, this robotic arm is originally from the BCN3D Moveo robotic arm, an open source MIT license robotic arm, but seems to be deprecated, so I took it upon myself
to revitalize the arm and make some improvements.

Currently, I am working on
1. Replacing J1 and J2 with a differential (see (3D_Printing -> baseDifferential) for more details)
2. Writing code to avoid singularities
3. Incorporating Encoders to increase accuracy
4. Beginning scanning plants with 3D scanner (D435i) as a replacement EE
