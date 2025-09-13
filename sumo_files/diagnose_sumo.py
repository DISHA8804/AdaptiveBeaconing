"""
SUMO Diagnostic Script - Check configuration and fix common issues
"""

import os
import sys
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

def check_xml_validity(file_path):
    """Check if an XML file is valid"""
    try:
        ET.parse(file_path)
        return True, "Valid"
    except ET.ParseError as e:
        return False, f"XML Parse Error: {e}"
    except Exception as e:
        return False, f"Error: {e}"

def run_sumo_check(config_file):
    """Run SUMO with --check-route to validate configuration"""
    try:
        cmd = ['sumo', '-c', config_file]
        result = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
        return result.returncode == 0, result.stdout, result.stderr
    except subprocess.TimeoutExpired:
        return False, "", "Timeout during validation"
    except Exception as e:
        return False, "", str(e)

def diagnose_sumo_setup():
    """Comprehensive SUMO setup diagnosis"""
    print("🔧 SUMO Setup Diagnostic")
    print("=" * 50)
    
    # Check SUMO_HOME
    sumo_home = os.environ.get('SUMO_HOME')
    if not sumo_home:
        print("❌ SUMO_HOME not set")
        return False
    else:
        print(f"✅ SUMO_HOME: {sumo_home}")
    
    # Check SUMO executable
    try:
        result = subprocess.run(['sumo', '--version'], capture_output=True, text=True, timeout=10)
        if result.returncode == 0:
            print(f"✅ SUMO executable found: {result.stdout.strip().split()[1]}")
        else:
            print("❌ SUMO executable not working properly")
            return False
    except Exception as e:
        print(f"❌ SUMO executable error: {e}")
        return False
    
    # Check required files
    required_files = {
        'map.net.xml': 'Network file',
        'route.rou.xml': 'Route file', 
        'simulation.sumocfg': 'Configuration file'
    }
    
    print("\n📁 File Check:")
    all_files_exist = True
    for file, description in required_files.items():
        if os.path.exists(file):
            print(f"✅ {file} - {description}")
        else:
            print(f"❌ {file} - {description} - NOT FOUND")
            all_files_exist = False
    
    if not all_files_exist:
        return False
    
    # Check XML validity
    print("\n🔍 XML Validity Check:")
    for file in required_files.keys():
        if file.endswith('.xml') or file.endswith('.sumocfg'):
            is_valid, message = check_xml_validity(file)
            if is_valid:
                print(f"✅ {file}: {message}")
            else:
                print(f"❌ {file}: {message}")
                return False
    
    # Run SUMO validation
    print("\n🚦 SUMO Configuration Validation:")
    is_valid, stdout, stderr = run_sumo_check('simulation.sumocfg')
    
    if is_valid:
        print("✅ SUMO configuration is valid")
    else:
        print("❌ SUMO configuration has issues:")
        if stderr:
            print("STDERR:")
            print(stderr)
        if stdout:
            print("STDOUT:")
            print(stdout)
        return False
    
    print("\n✅ All diagnostics passed!")
    return True

def create_minimal_test_config():
    """Create a minimal test configuration to verify SUMO works"""
    print("\n🔧 Creating minimal test configuration...")
    
    # Create minimal network
    minimal_net = '''<?xml version="1.0" encoding="UTF-8"?>
<net version="1.9" junctionCornerDetail="5" limitTurnSpeed="5.50" xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance" xsi:noNamespaceSchemaLocation="http://sumo.dlr.de/xsd/net_file.xsd">

    <location netOffset="0.00,0.00" convBoundary="0.00,0.00,500.00,0.00" origBoundary="-10000000000.00,-10000000000.00,10000000000.00,10000000000.00" projParameter="!"/>

    <edge id="1to2" from="1" to="2" priority="1">
        <lane id="1to2_0" index="0" speed="13.89" length="500.00" shape="0.00,-1.60 500.00,-1.60"/>
    </edge>

    <junction id="1" x="0.00" y="0.00" type="dead_end" incLanes="" intLanes="" shape="0.00,0.00 0.00,-3.20"/>
    <junction id="2" x="500.00" y="0.00" type="dead_end" incLanes="1to2_0" intLanes="" shape="500.00,-3.20 500.00,0.00"/>

</net>'''
    
    # Create minimal routes
    minimal_routes = '''<?xml version="1.0" encoding="UTF-8"?>
<routes xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance" xsi:noNamespaceSchemaLocation="http://sumo.dlr.de/xsd/routes_file.xsd">
    <vType id="car" accel="2.6" decel="4.5" sigma="0.5" length="5.0" maxSpeed="16.67"/>
    <route id="route1" edges="1to2"/>
    <flow id="flow1" type="car" route="route1" begin="0" end="100" period="10" number="10"/>
</routes>'''
    
    # Create minimal config
    minimal_config = '''<?xml version="1.0" encoding="UTF-8"?>
<configuration xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance" xsi:noNamespaceSchemaLocation="http://sumo.dlr.de/xsd/sumoConfiguration.xsd">
    <input>
        <net-file value="test_minimal.net.xml"/>
        <route-files value="test_minimal.rou.xml"/>
    </input>
    <time>
        <begin value="0"/>
        <end value="100"/>
    </time>
    <report>
        <verbose value="false"/>
        <no-step-log value="true"/>
    </report>
</configuration>'''
    
    # Write test files
    try:
        with open('test_minimal.net.xml', 'w') as f:
            f.write(minimal_net)
        with open('test_minimal.rou.xml', 'w') as f:
            f.write(minimal_routes)
        with open('test_minimal.sumocfg', 'w') as f:
            f.write(minimal_config)
        
        print("✅ Minimal test files created")
        
        # Test the minimal configuration
        print("🧪 Testing minimal configuration...")
        is_valid, stdout, stderr = run_sumo_check('test_minimal.sumocfg')
        
        if is_valid:
            print("✅ Minimal configuration works!")
            
            # Try to run it
            try:
                result = subprocess.run(['sumo', '-c', 'test_minimal.sumocfg'], 
                                      capture_output=True, text=True, timeout=30)
                if result.returncode == 0:
                    print("✅ Minimal simulation runs successfully")
                    return True
                else:
                    print(f"❌ Minimal simulation failed: {result.stderr}")
                    return False
            except Exception as e:
                print(f"❌ Error running minimal simulation: {e}")
                return False
        else:
            print(f"❌ Minimal configuration failed: {stderr}")
            return False
            
    except Exception as e:
        print(f"❌ Error creating test files: {e}")
        return False
    finally:
        # Clean up test files
        for test_file in ['test_minimal.net.xml', 'test_minimal.rou.xml', 'test_minimal.sumocfg']:
            if os.path.exists(test_file):
                os.remove(test_file)

def fix_common_issues():
    """Fix common configuration issues"""
    print("\n🔧 Attempting to fix common issues...")
    
    # Check and fix simulation.sumocfg
    try:
        tree = ET.parse('simulation.sumocfg')
        root = tree.getroot()
        
        # Fix output tag if it exists as <o>
        output_tag = root.find('o')
        if output_tag is not None:
            print("🔧 Fixing <o> tag to <output>")
            output_tag.tag = 'output'
        
        # Ensure output directory exists
        output_dir = '../output'
        if not os.path.exists(output_dir):
            os.makedirs(output_dir, exist_ok=True)
            print(f"✅ Created output directory: {output_dir}")
        
        # Remove traci_server section for testing
        traci_server = root.find('traci_server')
        if traci_server is not None:
            print("🔧 Temporarily removing traci_server section")
            root.remove(traci_server)
        
        # Save fixed configuration
        tree.write('simulation_fixed.sumocfg', encoding='UTF-8', xml_declaration=True)
        print("✅ Created fixed configuration: simulation_fixed.sumocfg")
        
        # Test the fixed configuration
        print("🧪 Testing fixed configuration...")
        is_valid, stdout, stderr = run_sumo_check('simulation_fixed.sumocfg')
        
        if is_valid:
            print("✅ Fixed configuration is valid!")
            return True
        else:
            print(f"❌ Fixed configuration still has issues: {stderr}")
            return False
            
    except Exception as e:
        print(f"❌ Error fixing configuration: {e}")
        return False

def main():
    print("🚗 SUMO Problem Diagnostic Tool")
    print("=" * 40)
    
    # Run diagnostics
    if not diagnose_sumo_setup():
        print("\n🔧 Attempting fixes...")
        
        # Try to fix common issues
        if fix_common_issues():
            print("\n✅ Fixes applied successfully!")
            print("Try running your simulation again with the fixed config:")
            print("python adaptive_beaconing.py")
        else:
            # Try minimal test
            print("\n🧪 Testing with minimal configuration...")
            if create_minimal_test_config():
                print("\n💡 SUMO works with minimal config!")
                print("The issue is likely with your XML files.")
                print("Check the generated error messages above for specific issues.")
            else:
                print("\n❌ SUMO has fundamental issues.")
                print("Please check your SUMO installation.")
    else:
        print("\n✅ Everything looks good!")
        print("The connection issue might be temporary. Try:")
        print("1. Restart your command prompt")
        print("2. Make sure no other SUMO processes are running")
        print("3. Try running the simulation again")

if __name__ == "__main__":
    main()