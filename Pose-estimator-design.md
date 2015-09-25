# Document intention

Motivations, requirements, general or concrete ideas for the pose estimator design.

# Preamble and motivation

## Lash

In the short-term, I hope to implement my PhD and post-doc research in a real-time filter on the Leng and Flatfish vehicles. Publications will spin out as a result of the novelty of implementing these algorithms in real-time on a robotic vehicle. Previously they have existed primarily as research on logged data, with filters running offline. Subsequently, new research possibilities exist due to real-time capability.

Additionally, other aspects which would be useful in a future filter include:
* Handling the delays elegantly (stream-aligner has some issues).
* Tracking correlations in measurements/models where they exist (like biases)
* Integration into SLAM back-ends, in a fashion which is theoretically sound (I still have some doubts about this). But in the mid-water, where ADCP-aiding is operating, SLAM is not undertaken.

# Requirements

## Lash

* desired functionalities in **bold**.

Requirements for ADCP-aiding include:
* **Extra states** (bias_adcp, v_current)
* The ability to do **combined state removal/addition** (i.e. marginalization of old water currents states and adding new ones).
* Update step with ADCP (i.e. **non-linear measurement models**)

In the future, it would be a fruitful research direction to include a combined IMU and dynamic model with ADCP-aiding. We could achieve this with a delayed-state filter. For the long term, a **delayed state filter** to handle the delays, rather than the stream aligner, might make sense as well. 

Also, the usage of **different process models**, such as IMU or the dynamic model will be useful for the prediction step in the filters.

Also, heading estimation could be improved for the underwater vehicles by **tightly coupling the orientation estimation**.

# Ideas for development

**Lash**: **Extra states** is required for further filter design. From a usage perspective:
* Use config files to define a state vector (with a minimum of PoseWithVelocity available) - This needs new config files
* Use config files to define the possible incoming measurements (already exists to some extent in the callback definitions).

So we either have a flexible state vector, or mixing and adding from a set of possible state vectors additions. The first option is the most general, but potentially overkill. The second option could inherit from a base, but then have more specificity. E.g. you have these state components and options:
* +IMU_biases true/false
* +Water_current_estimation true/false
* +Yaw bias true/false
Then you have the option of selecting what parts of the state vector you need.

To implement this, you need to be able to define the new state vector, and covariance. 

1. First look at the config, and decide the size and locations of states for the state vector and covariance. These are currently defined in PoseUKF.hpp and Measurement.hpp. 

2. Inherit from either the existing PoseWithVelocity, or develop a new base for the 12D state which is extendable.

**chtz**: The “MTK-Way” of defining the state would be to define it using the MTK_BUILD_MANIFOLD macro (this could of course also be done manually). I don’t see a very elegant way to define the state, other than inside a C++-header (i.e., you at least need to typedef for each project what the state of your PoseEstimator shall be).
The PoseEstimator needs to know the Pose-type (e.g., as a template argument), but can derive its covariance itself. The process model will depend on your Pose type, probably it should be defined at the same place as the Pose? Are there any use-cases which don’t involve gyro+accelerometer, or are there use-cases with multiple accelerometers?
Measurements can inherit from a virtual base-class, but they need to know the Pose-type, as well, but then the actual function should simply take the parts of the State it needs, do some calculations and return a value.
I haven’t thought a lot about the details, I’ll probably send something around in the near future ...

**Lash**: @chtz I also was opting for MTK_BUILD_MANIFOLD. I too didn't see an elegant way to define the state, so I will probably start on making a specific filter for my requirements (ADCP). Perhaps this is one way to go? Since the headers need to be defined anyway.
I will probably want to keep it somewhat generic, as I'd want to start basically how we have it now, so without gyro+accelerometer treatment, and just using the orientation estimator. Then go from there.

**Lash**: Sascha mentioned classloader plugins as a possible solution: http://wiki.ros.org/class_loader

For **combined state removal/addition**, these can be functions to be implemented after the other requirements.

For **non-linear measurement models**, a rewriting of the existing update step is required.

For **different process models**, you also define in a config file what process model you use out of the available ones. Using multiple ones at once would be a future addition with a delayed state filter, for example.

Here is a paper regarding a **delayed state UKF** which I have come across before, mentioned in our meeting: http://ieeexplore.ieee.org/xpls/abs_all.jsp?arnumber=5779652&tag=1 . This requires **state augmentation** (state vector and covariance size isn’t constant). In order to use this in our context, we need to be able to predict the time of the measurement which will be delayed, which is possible with high-delay measurements like USBL. I would argue that using this high-delay framework for the DVL and other high-rate, low-delay sensors may not be necessary as long as the update rates can be fixed (which is hopefully what we do now).

We can **tightly couple the orientation estimator** functionality into pose_estimator, since the MTK framework is able to deal with singularities in orientation already, and this allows better bias estimation (and removes the ambiguity regarding assuming near zero velocity in an attitude heading reference system). Aspects like Earth rotation could be dealt in this new filter.



***
## First draft of a new PoseEstimator.

chtz: I guess the decision whether or not to estimate Biasses, EarthRotation, or other additional states (e.g., water current velocities), has to be done at compile time. If this is passed as template argument, the user can simply make a `typedef PoseEstimator<true, false, VelocityVector> MyPoseEstimator`.

	template<bool estimateBias, bool estimateEarthRotation, class AdditionalState=void>
	class PoseEstimator {
		// template magic to compose state depending on template parameters
		// State will inherit from PoseWithVelocities, which inherits from Pose
		// State has an AdditionalState member (unless this is void)
		typedef TO_BE_IMPLEMENTET State;
		
		struct Configuration {
			double latitude, altitude;  // values required for compensation of earth rotation and estimating local gravity
			// accuracies of IMU:
			double gyro_white_noise, gyro_drift;
			double acc_white_noise, acc_drift;
		};
		
		// virtual measurement class
		struct Measurement {
			// custom measurement function, which shall depend only on the state it is getting passed:
			virtual VectorXd measure(const State& state) const = 0;
			
			// expected measurement value and covariance
			// these could also be const references, to reduce copying memory:
			VectorXd measurement;
			MatrixXd covariance;
		};
		
		// the actual filter
		ukfom::ukf<State> filter;
		
	public:
		const State& getState() const;
		const Matrix<...>& getCovariance() const; // probably also introduce methods to directly get partial covariances?
		
		void configure(const Configuration& config);
		void reset(const State& init, const Matrix<...>& cov); // perhaps some alternatives to init the covariances, e.g. passing just the diagonal

		void propagate(const Vector3d& gyro, const Vector3d& accelerometer, const Time& time_stamp);
		void measure(const Measurement& meas, const Time& time_stamp);
	};


If someone wants a pure orientation estimator, a velocity==0 measurement can be added.
A depth-measurement could be implemented like this:

	struct DepthMeasurement : public MyPoseEstimator::Measurement {
		DepthMeasurement(const double& depth, const double& sigma) : measurement(1), covariance(1,1) {
			measurement(0)=depth;
			covariance(0,0)=sigma*sigma;
		}
		VectorXd measure(const State& state) const {
			VectorXd ret(1);
			ret(0)= state.position.z();
		}
	}

#### Lash:

Since it has to be decided at compile time what the filter looks like, then it seems we have to make specific filters and then select through configuration which one we want? I was thinking something like this for the ADCP-aided filter for `typedef TO_BE_IMPLEMENTED State` (PoseUKF.hpp -> PoseUKFADCP.hpp):

    class PoseUKFADCP : public AbstractFilter
        {
        protected:
		// template magic to compose state depending on template parameters
		// State will inherit from PoseWithVelocities, which inherits from Pose
		// State has an AdditionalState member (unless this is void)

        typedef MTK::SO3<double> MTKRotationType;
        typedef PoseWithVelocity<MTKRotationType> PoseState;
        typedef MTK::vect<4, double> ADCPBias;
        typedef MTK::vect<60, double> VCurrent;
        //Define a Compound manifold
        MTK_BUILD_MANIFOLD(PoseStateADCP, 
            ((PoseState, pose))      
            ((ADCPBias, adcp_bias))    
            ((VCurrent, v_current))
        );	                   
        typedef ukfom::mtkwrap<PoseStateADCP> WPoseState;
        typedef ukfom::ukf<WPoseState> MTK_UKF;

Then have something like this in PoseEstimator.cpp for the constructor:

    PoseEstimator::PoseEstimator(FilterType filter_type) :              last_measurement_time(base::Time::fromSeconds(0.0)), max_time_delta(base::infinity<double>())
    {
    switch (filter_type)
        {
        case UKF:
            filter.reset(new PoseUKF());
            break;
        case EKF:
            filter.reset(new PoseEKF());
            break;
        case UKFADCP:
            filter.reset(new PoseUKFADCP());
            break;
        default:
            filter.reset(new PoseUKF());
        }
    }

And extending the covariance this way (Measurement.hpp -> MeasurementADCP.hpp):
    
    namespace pose_estimation
    {
        enum BodyStateMembers
        {
            BodyStateMemberX = 0,
            BodyStateMemberY,
            BodyStateMemberZ,
            BodyStateMemberRoll,
            BodyStateMemberPitch,
            BodyStateMemberYaw,
            BodyStateMemberVx,
            BodyStateMemberVy,
            BodyStateMemberVz,
            BodyStateMemberVroll,
            BodyStateMemberVpitch,
            BodyStateMemberVyaw,
            ADCPBias,
            VCurrent = 16
        };

        const int BODY_STATE_SIZE = 76;
  
        typedef Eigen::Matrix<double, BODY_STATE_SIZE, BODY_STATE_SIZE> Covariance;


##### chtz:
I don't like the idea of using enums to access sub-variables. MTK provides functions, which use member-pointers, to do the same:

    subblock(covariance, &State::velocity); // read-writable sublock of covariance matrix

Also, I'd like to get rid of anything regarding Euler-angles. Angular velocities are always in scaled-axis format (whether in body or in world-frame is open for debate), and for covariances it should be the same.
If you need a measurement, that measures just the yaw-angle, implement a measurement-function similar to this:

    double measureYaw(const State& state) {
        Vector3d rotatedAxis = state.orientation * Vector3d::UnitX();
        return atan2(rotatedAxis.y(), rotatedAxis.x());
    }

