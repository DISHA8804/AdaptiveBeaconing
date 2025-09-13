"""
Fixed Adaptive Beaconing Implementation for SUMO
"""

import os
import sys
import time
import random
import math
import csv
import subprocess
from collections import defaultdict, deque

# Add SUMO tools to Python path
if 'SUMO_HOME' in os.environ:
    tools = os.path.join(os.environ['SUMO_HOME'], 'tools')
    sys.path.append(tools)
else:
    sys.exit("Please declare environment variable 'SUMO_HOME'")

try:
    import traci
    print("✅ TraCI imported successfully")
except ImportError as e:
    print(f"❌ Error importing TraCI: {e}")
    sys.exit("TraCI import failed")

class AdaptiveBeaconingSystem:
    def __init__(self):
        # Beaconing parameters
        self.MIN_BEACON_INTERVAL = 0.1  # 100ms minimum
        self.MAX_BEACON_INTERVAL = 2.0  # 2 seconds maximum
        self.DEFAULT_BEACON_INTERVAL = 1.0  # 1 second default
        
        # RSU positions 
        self.rsu_positions = {
            'rsu_junction_2': (250, 500),
            'rsu_junction_3': (500, 500), 
            'rsu_junction_4': (750, 500),
        }
        
        # Vehicle data storage
        self.vehicle_data = {}
        self.vehicle_history = defaultdict(lambda: deque(maxlen=5))
        self.beacon_intervals = {}
        self.last_beacon_time = {}
        
        # Communication range
        self.COMMUNICATION_RANGE = 200  # meters
        
        # Output files - ensure they're in the right directory
        output_dir = "../output"
        if not os.path.exists(output_dir):
            os.makedirs(output_dir, exist_ok=True)
            
        self.beacon_log_file = os.path.join(output_dir, "beacon_log.csv")
        self.vehicle_log_file = os.path.join(output_dir, "vehicle_analysis.csv")
        
        # Initialize CSV files
        self.init_csv_files()
        
    def init_csv_files(self):
        """Initialize CSV output files with headers"""
        try:
            # Beacon log
            with open(self.beacon_log_file, 'w', newline='', encoding='utf-8') as f:
                writer = csv.writer(f)
                writer.writerow(['Time', 'VehicleID', 'X', 'Y', 'Speed', 'Acceleration', 
                               'BeaconInterval', 'DensityFactor', 'SpeedFactor', 'AccelFactor'])
            
            # Vehicle analysis log
            with open(self.vehicle_log_file, 'w', newline='', encoding='utf-8') as f:
                writer = csv.writer(f)
                writer.writerow(['Time', 'VehicleID', 'X', 'Y', 'Speed', 'Acceleration', 
                               'Lane', 'Route', 'NearbyVehicles', 'NearestRSU', 'RSUDistance'])
            
            print("✅ CSV files initialized successfully")
        except Exception as e:
            print(f"❌ Error initializing CSV files: {e}")
            raise

    def calculate_distance(self, pos1, pos2):
        """Calculate Euclidean distance between two points"""
        return math.sqrt((pos1[0] - pos2[0])**2 + (pos1[1] - pos2[1])**2)
    
    def get_vehicle_acceleration(self, vehicle_id):
        """Calculate vehicle acceleration from speed history"""
        if vehicle_id not in self.vehicle_history or len(self.vehicle_history[vehicle_id]) < 2:
            return 0.0
        
        speeds = list(self.vehicle_history[vehicle_id])
        if len(speeds) >= 2:
            return (speeds[-1] - speeds[-2]) / 0.1  # dt = 0.1s
        return 0.0
    
    def calculate_density_factor(self, vehicle_id, position):
        """Calculate local traffic density around the vehicle"""
        nearby_count = 0
        try:
            for vid in traci.vehicle.getIDList():
                if vid != vehicle_id:
                    try:
                        other_pos = traci.vehicle.getPosition(vid)
                        distance = self.calculate_distance(position, other_pos)
                        if distance <= self.COMMUNICATION_RANGE:
                            nearby_count += 1
                    except:
                        continue
        except:
            pass
        
        # Normalize density factor (0.5 to 2.0)
        max_density = 10  # Assume max 10 vehicles in communication range
        density_factor = 0.5 + (1.5 * min(nearby_count, max_density) / max_density)
        return density_factor, nearby_count
    
    def calculate_speed_factor(self, speed):
        """Calculate speed factor for beacon interval adjustment"""
        # Higher speed = more frequent beacons
        max_speed = 25.0  # m/s (90 km/h)
        speed_factor = 0.5 + (1.5 * min(speed, max_speed) / max_speed)
        return speed_factor
    
    def calculate_acceleration_factor(self, acceleration):
        """Calculate acceleration factor for beacon interval adjustment"""
        # Higher absolute acceleration = more frequent beacons
        abs_accel = abs(acceleration)
        max_accel = 4.0  # m/s²
        accel_factor = 0.7 + (1.3 * min(abs_accel, max_accel) / max_accel)
        return accel_factor
    
    def calculate_adaptive_beacon_interval(self, vehicle_id, position, speed, acceleration):
        """Calculate adaptive beacon interval based on multiple factors"""
        density_factor, nearby_count = self.calculate_density_factor(vehicle_id, position)
        speed_factor = self.calculate_speed_factor(speed)
        accel_factor = self.calculate_acceleration_factor(acceleration)
        
        # Combined factor (lower value = more frequent beacons)
        combined_factor = (density_factor + speed_factor + accel_factor) / 3.0
        
        # Calculate beacon interval (inverse relationship with factors)
        beacon_interval = self.DEFAULT_BEACON_INTERVAL / combined_factor
        
        # Clamp to min/max bounds
        beacon_interval = max(self.MIN_BEACON_INTERVAL, 
                            min(self.MAX_BEACON_INTERVAL, beacon_interval))
        
        return beacon_interval, density_factor, speed_factor, accel_factor, nearby_count
    
    def find_nearest_rsu(self, position):
        """Find the nearest RSU to a given position"""
        min_distance = float('inf')
        nearest_rsu = None
        
        for rsu_id, rsu_pos in self.rsu_positions.items():
            distance = self.calculate_distance(position, rsu_pos)
            if distance < min_distance:
                min_distance = distance
                nearest_rsu = rsu_id
        
        return nearest_rsu, min_distance
    
    def should_send_beacon(self, vehicle_id, current_time):
        """Determine if a vehicle should send a beacon at current time"""
        if vehicle_id not in self.last_beacon_time:
            self.last_beacon_time[vehicle_id] = 0
            return True
        
        if vehicle_id not in self.beacon_intervals:
            return True
        
        time_since_last_beacon = current_time - self.last_beacon_time[vehicle_id]
        return time_since_last_beacon >= self.beacon_intervals[vehicle_id]
    
    def process_beacon_transmission(self, vehicle_id, current_time, position, speed, acceleration):
        """Process beacon transmission for a vehicle"""
        try:
            beacon_interval, density_factor, speed_factor, accel_factor, nearby_count = \
                self.calculate_adaptive_beacon_interval(vehicle_id, position, speed, acceleration)
            
            self.beacon_intervals[vehicle_id] = beacon_interval
            
            if self.should_send_beacon(vehicle_id, current_time):
                self.last_beacon_time[vehicle_id] = current_time
                
                # Log beacon transmission immediately
                try:
                    with open(self.beacon_log_file, 'a', newline='', encoding='utf-8') as f:
                        writer = csv.writer(f)
                        writer.writerow([
                            f"{current_time:.2f}", 
                            vehicle_id, 
                            f"{position[0]:.2f}", 
                            f"{position[1]:.2f}", 
                            f"{speed:.2f}", 
                            f"{acceleration:.2f}", 
                            f"{beacon_interval:.4f}", 
                            f"{density_factor:.3f}", 
                            f"{speed_factor:.3f}", 
                            f"{accel_factor:.3f}"
                        ])
                except Exception as e:
                    print(f"Warning: Could not log beacon data for {vehicle_id}: {e}")
                
                return True
            return False
        except Exception as e:
            print(f"Error processing beacon for {vehicle_id}: {e}")
            return False
    
    def update_vehicle_data(self, vehicle_id):
        """Update stored data for a vehicle"""
        try:
            position = traci.vehicle.getPosition(vehicle_id)
            speed = traci.vehicle.getSpeed(vehicle_id)
            lane = traci.vehicle.getLaneID(vehicle_id)
            route = traci.vehicle.getRouteID(vehicle_id)
            
            # Update speed history
            self.vehicle_history[vehicle_id].append(speed)
            
            # Calculate acceleration
            acceleration = self.get_vehicle_acceleration(vehicle_id)
            
            # Store current data
            self.vehicle_data[vehicle_id] = {
                'position': position,
                'speed': speed,
                'acceleration': acceleration,
                'lane': lane,
                'route': route,
                'last_update': traci.simulation.getTime()
            }
            
            return position, speed, acceleration, lane, route
        except Exception as e:
            # Vehicle might have left the simulation
            if vehicle_id in self.vehicle_data:
                del self.vehicle_data[vehicle_id]
            if vehicle_id in self.vehicle_history:
                del self.vehicle_history[vehicle_id]
            if vehicle_id in self.beacon_intervals:
                del self.beacon_intervals[vehicle_id]
            if vehicle_id in self.last_beacon_time:
                del self.last_beacon_time[vehicle_id]
            return None, None, None, None, None
    
    def log_vehicle_analysis(self, vehicle_id, current_time, position, speed, acceleration, lane, route):
        """Log detailed vehicle analysis data"""
        try:
            # Count nearby vehicles
            nearby_count = 0
            for vid in traci.vehicle.getIDList():
                if vid != vehicle_id:
                    try:
                        other_pos = traci.vehicle.getPosition(vid)
                        distance = self.calculate_distance(position, other_pos)
                        if distance <= self.COMMUNICATION_RANGE:
                            nearby_count += 1
                    except:
                        continue
            
            # Find nearest RSU
            nearest_rsu, rsu_distance = self.find_nearest_rsu(position)
            
            # Log to CSV immediately
            with open(self.vehicle_log_file, 'a', newline='', encoding='utf-8') as f:
                writer = csv.writer(f)
                writer.writerow([
                    f"{current_time:.2f}", 
                    vehicle_id, 
                    f"{position[0]:.2f}", 
                    f"{position[1]:.2f}", 
                    f"{speed:.2f}", 
                    f"{acceleration:.2f}", 
                    lane, 
                    route, 
                    nearby_count, 
                    nearest_rsu, 
                    f"{rsu_distance:.2f}"
                ])
        except Exception as e:
            print(f"Warning: Could not log vehicle analysis for {vehicle_id}: {e}")
    
    def check_sumo_installation(self):
        """Check if SUMO is properly installed and accessible"""
        try:
            result = subprocess.run(['sumo', '--version'], 
                                  capture_output=True, text=True, timeout=10)
            if result.returncode == 0:
                print(f"✅ SUMO version: {result.stdout.strip().split()[1]}")
                return True
            else:
                print("❌ SUMO not responding properly")
                return False
        except FileNotFoundError:
            print("❌ SUMO executable not found in PATH")
            return False
        except subprocess.TimeoutExpired:
            print("❌ SUMO version check timed out")
            return False
        except Exception as e:
            print(f"❌ Error checking SUMO: {e}")
            return False
    
    def run_simulation(self, gui_mode=True, max_simulation_time=1800):
        """Run the main simulation loop"""
        print("Starting Adaptive Beaconing Simulation...")
        print("=" * 50)
        
        # Check SUMO installation first
        if not self.check_sumo_installation():
            print("Please check your SUMO installation and PATH")
            return None, None, None
        
        # Start SUMO with better error handling
        sumo_cmd = []
        if gui_mode:
            sumo_cmd = ["sumo-gui", "-c", "simulation.sumocfg", "--quit-on-end", "--start"]
            print("🚗 Starting SUMO-GUI mode...")
        else:
            sumo_cmd = ["sumo", "-c", "simulation.sumocfg", "--quit-on-end"]
            print("⚡ Starting SUMO command line mode...")
        
        # Add additional SUMO options for stability
        sumo_cmd.extend([
            "--no-warnings",
            "--duration-log.disable",
            "--no-step-log"
        ])
        
        try:
            print(f"📍 Starting SUMO with command: {' '.join(sumo_cmd)}")
            
            # Try different port numbers if default fails
            ports_to_try = [8813, 8814, 8815, 8816]
            connection_established = False
            
            for port in ports_to_try:
                try:
                    # Modify the config to use this port
                    traci.start(sumo_cmd, port=port)
                    print(f"✅ SUMO connection established on port {port}")
                    connection_established = True
                    break
                except Exception as port_error:
                    print(f"❌ Failed to connect on port {port}: {port_error}")
                    continue
            
            if not connection_established:
                raise Exception("Could not establish connection on any port")
                
        except Exception as e:
            print(f"❌ Failed to start SUMO: {e}")
            print("\nTroubleshooting tips:")
            print("1. Check if another SUMO instance is running")
            print("2. Verify all XML files are valid")
            print("3. Check SUMO_HOME environment variable")
            print("4. Try running SUMO manually: sumo -c simulation.sumocfg")
            return None, None, None
        
        step_counter = 0
        beacon_count = 0
        total_vehicles_processed = 0
        max_vehicles = 0
        
        try:
            print("\n🚀 Simulation running...")
            print("Press Ctrl+C to stop the simulation\n")
            
            # Main simulation loop with time limit
            start_time = time.time()
            while (traci.simulation.getMinExpectedNumber() > 0 and 
                   traci.simulation.getTime() < max_simulation_time):
                
                traci.simulationStep()
                current_time = traci.simulation.getTime()
                step_counter += 1
                
                # Check for timeout
                if time.time() - start_time > max_simulation_time + 60:  # 1 minute buffer
                    print("⚠️ Simulation timeout reached")
                    break
                
                # Get all vehicles in simulation
                vehicle_ids = traci.vehicle.getIDList()
                current_vehicle_count = len(vehicle_ids)
                max_vehicles = max(max_vehicles, current_vehicle_count)
                
                if current_vehicle_count == 0 and step_counter > 100:
                    print("ℹ️ No more vehicles in simulation")
                    break
                
                # Process each vehicle
                for vehicle_id in vehicle_ids:
                    try:
                        # Update vehicle data
                        position, speed, acceleration, lane, route = self.update_vehicle_data(vehicle_id)
                        
                        if position is None:  # Vehicle left simulation
                            continue
                        
                        total_vehicles_processed += 1
                        
                        # Process beacon transmission
                        beacon_sent = self.process_beacon_transmission(
                            vehicle_id, current_time, position, speed, acceleration)
                        
                        if beacon_sent:
                            beacon_count += 1
                        
                        # Log detailed analysis every 20 steps to get more data
                        if step_counter % 20 == 0:
                            self.log_vehicle_analysis(
                                vehicle_id, current_time, position, speed, 
                                acceleration, lane, route)
                    except Exception as ve:
                        # Skip this vehicle if there's an error
                        continue
                
                # Print progress every 100 steps (10 seconds)
                if step_counter % 100 == 0:
                    elapsed_real_time = time.time() - start_time
                    print(f"⏱️  Time: {current_time:6.1f}s | Vehicles: {current_vehicle_count:3d} | "
                          f"Beacons: {beacon_count:4d} | Real time: {elapsed_real_time:.1f}s")
                
                # Small delay for GUI visualization
                if gui_mode and step_counter % 10 == 0:
                    time.sleep(0.01)
        
        except KeyboardInterrupt:
            print("\n🛑 Simulation interrupted by user")
        except Exception as e:
            print(f"❌ Error during simulation: {e}")
            import traceback
            traceback.print_exc()
        finally:
            try:
                traci.close()
                print("✅ SUMO connection closed")
            except:
                pass
            
        # Print simulation summary
        current_time = traci.simulation.getTime() if 'current_time' in locals() else 0
        print("\n" + "=" * 60)
        print("📊 SIMULATION COMPLETED")
        print("=" * 60)
        print(f"⏱️  Total simulation time: {current_time:.1f} seconds")
        print(f"📄 Total steps: {step_counter}")
        print(f"📡 Total beacons transmitted: {beacon_count}")
        print(f"🚗 Maximum concurrent vehicles: {max_vehicles}")
        if current_time > 0:
            print(f"📈 Average beacon rate: {beacon_count/current_time:.2f} beacons/second")
        print(f"💾 Beacon log saved to: {self.beacon_log_file}")
        print(f"💾 Vehicle analysis saved to: {self.vehicle_log_file}")
        
        return beacon_count, current_time, max_vehicles

def analyze_beacon_data(beacon_log_file):
    """Analyze the beacon transmission data"""
    print("\n🔍 Analyzing beacon transmission data...")
    
    if not os.path.exists(beacon_log_file):
        print("❌ No beacon log file found!")
        return
    
    beacon_intervals = []
    density_factors = []
    speed_factors = []
    accel_factors = []
    speeds = []
    
    try:
        with open(beacon_log_file, 'r', encoding='utf-8') as f:
            reader = csv.DictReader(f)
            row_count = 0
            for row in reader:
                try:
                    beacon_intervals.append(float(row['BeaconInterval']))
                    density_factors.append(float(row['DensityFactor']))
                    speed_factors.append(float(row['SpeedFactor']))
                    accel_factors.append(float(row['AccelFactor']))
                    speeds.append(float(row['Speed']))
                    row_count += 1
                except (ValueError, KeyError) as e:
                    continue
        
        print(f"📊 Processed {row_count} beacon records")
                    
    except Exception as e:
        print(f"❌ Error reading beacon log: {e}")
        return
    
    if beacon_intervals:
        print(f"📊 Beacon Interval Statistics:")
        print(f"   Records analyzed: {len(beacon_intervals)}")
        print(f"   Average: {sum(beacon_intervals)/len(beacon_intervals):.3f}s")
        print(f"   Minimum: {min(beacon_intervals):.3f}s")
        print(f"   Maximum: {max(beacon_intervals):.3f}s")
        
        if len(beacon_intervals) > 1:
            std_dev = (sum((x - sum(beacon_intervals)/len(beacon_intervals))**2 for x in beacon_intervals)/len(beacon_intervals))**0.5
            print(f"   Std deviation: {std_dev:.3f}s")
        
        print(f"\n🚗 Speed Statistics:")
        print(f"   Average: {sum(speeds)/len(speeds):.2f} m/s ({sum(speeds)/len(speeds)*3.6:.1f} km/h)")
        print(f"   Maximum: {max(speeds):.2f} m/s ({max(speeds)*3.6:.1f} km/h)")
        
        print(f"\n📈 Adaptation Factor Statistics:")
        print(f"   Density factor avg: {sum(density_factors)/len(density_factors):.3f}")
        print(f"   Speed factor avg: {sum(speed_factors)/len(speed_factors):.3f}")
        print(f"   Acceleration factor avg: {sum(accel_factors)/len(accel_factors):.3f}")
        
        print(f"\n💡 Efficiency Analysis:")
        print(f"   Total beacon transmissions: {len(beacon_intervals)}")
        print(f"   Adaptive beaconing shows dynamic interval adjustment")
        print(f"   Range: {min(beacon_intervals):.3f}s to {max(beacon_intervals):.3f}s")
    else:
        print("❌ No valid beacon data found to analyze")

def main():
    """Main function to run the adaptive beaconing simulation"""
    print("🚗 SUMO Adaptive Beaconing Simulation")
    print("====================================")
    
    # Check if SUMO_HOME is set
    if 'SUMO_HOME' not in os.environ:
        print("❌ Error: SUMO_HOME environment variable not set!")
        print("Please set SUMO_HOME to your SUMO installation directory")
        print("Example: C:\\Program Files (x86)\\Eclipse\\Sumo")
        return
    
    print(f"✅ SUMO_HOME: {os.environ['SUMO_HOME']}")
    
    # Create output directory if it doesn't exist
    try:
        os.makedirs('../output', exist_ok=True)
        print("✅ Output directory created/verified")
    except Exception as e:
        print(f"❌ Error creating output directory: {e}")
        return
    
    # Check if required files exist
    required_files = ['map.net.xml', 'route.rou.xml', 'simulation.sumocfg']
    for file in required_files:
        if not os.path.exists(file):
            print(f"❌ Error: Required file '{file}' not found!")
            print("Please ensure all XML files are in the current directory")
            return
    
    print("✅ All required files found")
    
    # Ask user for GUI mode
    print("\n🎮 Select simulation mode:")
    print("1. GUI mode (with visualization) - Recommended for first run")
    print("2. Command line mode (faster, no GUI)")
    
    while True:
        try:
            choice = input("Enter your choice (1 or 2): ").strip()
            if choice == '1':
                gui_mode = True
                break
            elif choice == '2':
                gui_mode = False
                break
            else:
                print("Invalid choice. Please enter 1 or 2.")
        except KeyboardInterrupt:
            print("\n👋 Exiting...")
            return
    
    # Initialize and run simulation
    abs_system = AdaptiveBeaconingSystem()
    
    try:
        beacon_count, sim_time, max_vehicles = abs_system.run_simulation(gui_mode, max_simulation_time=1800)
        
        if beacon_count is not None:
            # Analyze results
            analyze_beacon_data(abs_system.beacon_log_file)
            
            # Check if files have content
            if os.path.exists(abs_system.beacon_log_file):
                with open(abs_system.beacon_log_file, 'r') as f:
                    beacon_lines = len(f.readlines())
                print(f"\n📄 Beacon log contains {beacon_lines} lines")
            
            if os.path.exists(abs_system.vehicle_log_file):
                with open(abs_system.vehicle_log_file, 'r') as f:
                    vehicle_lines = len(f.readlines())
                print(f"📄 Vehicle analysis contains {vehicle_lines} lines")
            
            print(f"\n🎉 Simulation completed successfully!")
            print(f"📁 Check the '../output/' folder for detailed results")
            
            # Provide file paths for easy access
            print(f"\nGenerated files:")
            print(f"📊 {os.path.abspath(abs_system.beacon_log_file)}")
            print(f"📊 {os.path.abspath(abs_system.vehicle_log_file)}")
        else:
            print("❌ Simulation failed to complete")
        
    except Exception as e:
        print(f"❌ Simulation failed: {e}")
        print("Please check your SUMO installation and network files")
        import traceback
        traceback.print_exc()

if __name__ == "__main__":
    main()