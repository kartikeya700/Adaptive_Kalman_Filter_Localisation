Reference Paper 
Section I - The paper is trying to set up the noise covariance matrices Q (process noise) and R (measurement noise) using an estimation approach instead of trial and error. Q is adjusted using an innovation based method and R using a residual based method.
Section II - It explains the setup of a dynamic state estimation model for a synchronous machine, how we use modified euler method (converting the DSE to a discrete state space model).

Reference Book
Ch - 4: 
- We use Gaussians to model sensor outputs as sensors have noise, this noise is represented by variance in Gaussian which basically tells how much belief/confidence we have in that value. 
- Gaussian probabilities are used for tracking, we use two equations named as predict and update for calculating the new probability distributions of the output/states of the system.
Predict = Initial + Function used to predict the next state
Update = Likelihood of measurement * Predict
- Now for Gaussians, when we add two gaussians we get a gaussian with mean as sum of means and variance as sum of variances so, Prior is represented by N(u1+u2, v1^2+v2^2)
When we multiply two gaussians, we get another gaussian proportional to some gaussian basically, for prior*likelihood the distribution will be, N(v1^2u2+v2^2u1/v1^2+v2^2, v1^2v2^2/v1^2+v2^2)
- We can think of multiplication like if we have one value vs if we have two values we will be able to predict the result and be more confident about it thus reducing variance (less wide lobe in gaussian)
- We can write the mean for the product of two gaussians as u = W1u1 + W2u2 and W2 = 1-W1 so, u = Ku1 + (1-K)u2, K here is called the Kalman gain it tells us how much we trust the measurement and how much we distrust the prediction
- The Kalman filter equations are :
1. Predict : x' = x + dx; P' = P + Q where, x, P ares the mean value and variance of prior state and dx, Q are the mean and variance of the movement or 
2. Update : y (residual) = z - x' (z is mean of measurement), K = P'/P'+R (Kalman Gain), x = x' + Ky, P = (1-K)P'
- Kalman Filter under diff circumstances :
1. Extreme amount of noise in sensor data - filter works if the process error is very small that is if R >> P
2. Incorrect Process Variance - if we give wrong Q to the filter it would assume that its predictions are correct and stop responding to the measurements
3. Bad Initial Estimates - it gets corrected quickly if we are sure about our belief in sensor relatively and choose the filter variances match actual values
4. Large Noise and Bad Initial Estimate - The filter struggles but still corrects it though it takes a long time to do that. But if we ues our initial measurement as the initial position the filter corrects it faster depending on the amount of noise.
- The Kalman Filter breaks for non-linear systems even without noise or a bad initial guess. This is because we assume constant variance that is the signal changes at a constant speed but for non-linear systems that is not true so when we choose a value between prediction and measurement it is always guaranteed to lag the input as we assumed constant variance when calculating that.
- Fixed Gain Filter : as varaince converges to a constant value so does Kalman Gain (K) thus, we can just hard code it
- x : state of the system; P : varaince of the system; u : movement due to process; Q : noise in the process;
z : measurement; R : measurement noise
- Prior = estimated state before measurement is incorporated
Posterior = estimated state after measurement is incorporated

Ch - 6:
-