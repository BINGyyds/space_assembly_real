#!/usr/bin/env ruby

require 'minitest/autorun'
require 'rexml/document'
require 'yaml'

class CanonicalProfileContractTest < Minitest::Test
  PACKAGE_ROOT = File.expand_path('..', __dir__)

  CANONICAL_FILES = %w[
    config/robots/panda_attachment_v1.yaml
    config/controllers/classical_default.yaml
    config/controllers/se3_default.yaml
    config/trajectories/default_profiles.yaml
    config/advanced/controller_numerics.yaml
    config/recording/experiment.yaml
    config/recording/trajectory_tracking.yaml
    config/collision/panda_conservative_v1.yaml
  ].freeze

  FORBIDDEN_WRAPPERS = %w[
    space_assembly_controller cartesian_planner set_franka_load
    ft_sensor_calibrator ft_sensor_contact_wrench_publisher
    experiment_recorder trajectory_tracking_recorder
  ].freeze

  TORQUE_THRESHOLDS = [20, 20, 18, 18, 16, 14, 12].freeze
  FORCE_THRESHOLDS = [20, 20, 20, 25, 25, 25].freeze

  def load_yaml(relative_path)
    path = File.join(PACKAGE_ROOT, relative_path)
    assert(File.exist?(path), "missing canonical profile #{relative_path}")
    value = YAML.safe_load(File.read(path), aliases: false, filename: path)
    assert_kind_of(Hash, value, "#{relative_path} must be an unrooted map")
    value
  end

  def launch_args(xml)
    document = REXML::Document.new(xml)
    document.root.elements.each_with_object({}) do |element, args|
      next unless element.name == 'arg'

      args[element.attributes['name']] = {
        'default' => element.attributes['default'],
        'value' => element.attributes['value']
      }
    end
  end

  def test_canonical_profiles_are_unrooted_and_have_no_launch_substitutions
    CANONICAL_FILES.each do |relative_path|
      profile = load_yaml(relative_path)
      assert_empty(profile.keys & FORBIDDEN_WRAPPERS,
                   "#{relative_path} has a legacy wrapper")
      refute_includes(File.read(File.join(PACKAGE_ROOT, relative_path)), '$(',
                      "#{relative_path} must be deployable without roslaunch substitution")
    end
  end

  def test_robot_profile_is_the_single_physical_fact_record
    robot = load_yaml('config/robots/panda_attachment_v1.yaml')
    assert_equal(%w[arm_id base_frame_id ee_frame_id franka_load ft_compensation_calibration
                    gravity home_joint_position joint_names profile_name schema_version
                    sensor_extrinsics software_torque_limits tcp].sort, robot.keys.sort)
    assert_equal(1, robot.fetch('schema_version'))
    assert_equal('panda_attachment_v1', robot.fetch('profile_name'))
    assert_equal('panda', robot.fetch('arm_id'))
    assert_equal('panda_link0', robot.fetch('base_frame_id'))
    assert_equal('panda_EE', robot.fetch('ee_frame_id'))
    assert_equal((1..7).map { |i| "panda_joint#{i}" }, robot.fetch('joint_names'))
    assert_equal([0.0, -0.7853981633974483, 0.0, -2.356194490192345,
                  0.0, 1.5707963267948966, 0.7853981633974483],
                 robot.fetch('home_joint_position'))

    tcp = robot.fetch('tcp')
    assert_equal('attachment', tcp.fetch('tcp_frame_id'))
    assert_equal([-0.70710678, -0.70710678, 0.0,
                  0.70710678, -0.70710678, 0.0,
                  0.0, 0.0, 1.0], tcp.fetch('rotation_ee_tcp'))
    assert_equal([0.0, 0.0, 0.107], tcp.fetch('position_ee_tcp'))

    sensor = robot.fetch('sensor_extrinsics')
    assert_equal('ft_sensor', sensor.fetch('sensor_frame_id'))
    assert_equal([-1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 1.0],
                 sensor.fetch('rotation_tcp_sensor'))
    assert_equal([0.0, 0.0, 0.0488], sensor.fetch('position_tcp_sensor'))
    assert_equal([0.0, 0.0, -9.80665], robot.fetch('gravity').fetch('base'))

    load = robot.fetch('franka_load')
    assert_equal(0.609, load.fetch('mass'))
    assert_equal([0.0, 0.0, 0.132], load.fetch('center_of_mass_ee'))
    assert_equal([0.0003, 0.0, 0.0, 0.0, 0.0003, 0.0, 0.0, 0.0, 0.0002],
                 load.fetch('inertia_com_ee'))

    calibration = robot.fetch('ft_compensation_calibration')
    assert_equal(false, calibration.fetch('approved'))
    assert_equal(false, calibration.fetch('valid'))
    assert_equal('legacy_unverified', calibration.fetch('source'))
    assert_equal(0.184227275, calibration.fetch('mass'))
    assert_equal([0.0, 0.0, 0.0461319336], calibration.fetch('center_of_mass_tcp'))
    assert_equal([0.760384833, -1.02036425, 1.24905744],
                 calibration.fetch('force_bias_tcp'))
    assert_equal([0.0442778993, 0.0284940364, 0.00120937],
                 calibration.fetch('torque_bias_tcp'))
    %w[sensor_id calibration_version force_rmse torque_rmse condition_number sample_count].each do |key|
      refute(calibration.key?(key), "unverified calibration must omit invented #{key}")
    end

    limits = robot.fetch('software_torque_limits')
    assert_equal([60, 60, 60, 60, 10, 10, 10], limits.fetch('absolute_torque_limit'))
    assert_equal([800, 800, 800, 800, 800, 800, 800], limits.fetch('max_torque_rate'))
  end

  def test_control_and_trajectory_profiles_only_contain_owned_fields
    classical = load_yaml('config/controllers/classical_default.yaml')
    se3 = load_yaml('config/controllers/se3_default.yaml')
    assert_equal(%w[algorithm control_frame damping nullspace profile_name schema_version stiffness].sort,
                 classical.keys.sort)
    assert_equal(%w[algorithm apparent_inertia control_frame damping nullspace profile_name
                    schema_version stiffness].sort, se3.keys.sort)
    assert_equal(1, classical.fetch('schema_version'))
    assert_equal('classical_default', classical.fetch('profile_name'))
    assert_equal('classical', classical.fetch('algorithm'))
    assert_equal('base', classical.fetch('control_frame'))
    assert_equal([2000.0, 2000.0, 300.0, 100.0, 100.0, 100.0],
                 classical.fetch('stiffness'))
    assert_equal([100.0, 100.0, 100.0, 20.0, 20.0, 20.0],
                 classical.fetch('damping'))
    assert_equal({ 'stiffness' => 1.0, 'damping' => 0.5 },
                 classical.fetch('nullspace'))

    assert_equal(1, se3.fetch('schema_version'))
    assert_equal('se3_default', se3.fetch('profile_name'))
    assert_equal('se3', se3.fetch('algorithm'))
    assert_equal('tool', se3.fetch('control_frame'))
    assert_equal([2000.0, 2000.0, 2000.0, 500.0, 500.0, 500.0],
                 se3.fetch('stiffness'))
    assert_equal([100.0, 100.0, 100.0, 50.0, 50.0, 50.0],
                 se3.fetch('damping'))
    assert_equal({ 'stiffness' => 1.0, 'damping' => 0.5 },
                 se3.fetch('nullspace'))
    assert_equal([1.0, 1.0, 1.0, 1.0, 1.0, 1.0], se3.fetch('apparent_inertia'))

    advanced = load_yaml('config/advanced/controller_numerics.yaml')
    assert_equal(%w[jacobian_dot_cutoff_hz operational_space_damping
                    pseudoinverse_damping schema_version].sort, advanced.keys.sort)
    assert_equal(1, advanced.fetch('schema_version'))
    assert_equal(1.0e-4, advanced.fetch('pseudoinverse_damping'))
    assert_equal(1.0e-4, advanced.fetch('operational_space_damping'))
    assert_equal(10.0, advanced.fetch('jacobian_dot_cutoff_hz'))

    catalog = load_yaml('config/trajectories/default_profiles.yaml')
    assert_equal(%w[catalog_name command_sender planner profiles schema_version].sort,
                 catalog.keys.sort)
    assert_equal('default_profiles', catalog.fetch('catalog_name'))
    assert_equal(%w[benchmark circle_test single_test spiral_collection].sort,
                 catalog.fetch('profiles').keys.sort)
    %w[topics frames tcp].each { |key| refute(catalog.key?(key)) }
  end

  def test_recording_profiles_are_unrooted_and_do_not_duplicate_robot_facts
    %w[experiment trajectory_tracking].each do |name|
      recording = load_yaml("config/recording/#{name}.yaml")
      assert_equal(1, recording.fetch('schema_version'))
      assert_equal(name, recording.fetch('profile_name'))
      %w[topics frames tcp].each { |key| refute(recording.key?(key)) }
    end
  end

  def test_collision_profile_is_approved_and_uses_all_conservative_arrays
    collision = load_yaml('config/collision/panda_conservative_v1.yaml')
    assert_equal(%w[approved lower_force_thresholds_acceleration
                    lower_force_thresholds_nominal lower_torque_thresholds_acceleration
                    lower_torque_thresholds_nominal profile_id profile_version schema_version service
                    upper_force_thresholds_acceleration upper_force_thresholds_nominal
                    upper_torque_thresholds_acceleration upper_torque_thresholds_nominal].sort,
                 collision.keys.sort)
    assert_equal(1, collision.fetch('schema_version'))
    assert_equal('panda_conservative', collision.fetch('profile_id'))
    assert_equal(1, collision.fetch('profile_version'))
    assert_equal(true, collision.fetch('approved'))
    %w[lower_torque_thresholds_acceleration upper_torque_thresholds_acceleration
       lower_torque_thresholds_nominal upper_torque_thresholds_nominal].each do |key|
      assert_equal(TORQUE_THRESHOLDS, collision.fetch(key))
    end
    %w[lower_force_thresholds_acceleration upper_force_thresholds_acceleration
       lower_force_thresholds_nominal upper_force_thresholds_nominal].each do |key|
      assert_equal(FORCE_THRESHOLDS, collision.fetch(key))
    end
    assert_equal('/franka_control/set_full_collision_behavior',
                 collision.fetch('service').fetch('name'))
    assert_equal(5.0, collision.fetch('service').fetch('wait_timeout'))
  end

  def test_launch_loaders_replace_exact_absolute_namespaces
    robot_loader = File.join(PACKAGE_ROOT, 'launch/load_robot_profile.launch')
    control_loader = File.join(PACKAGE_ROOT, 'launch/load_control_profiles.launch')
    assert(File.exist?(robot_loader), 'missing load_robot_profile.launch')
    assert(File.exist?(control_loader), 'missing load_control_profiles.launch')

    robot_xml = File.read(robot_loader)
    %w[profile_name validated_profile_name profile_file profile_root_ns
       validated_profile_root_ns robot_config_ns validated_robot_config_ns].each do |arg|
      assert_match(/<arg name=["']#{arg}["']/, robot_xml)
    end
    assert_includes(robot_xml, ".startswith('/')")
    assert_includes(robot_xml, ".rstrip('/')")
    refute_includes(robot_xml, 'command="delete"')
    assert_match(/<group\s+ns="\$\(arg validated_robot_config_ns\)"\s+clear_params="true">\s*<rosparam\s+command="load"/m,
                 robot_xml)

    robot_args = launch_args(robot_xml)
    robot_name_guard = robot_args.fetch('validated_profile_name').fetch('value')
    assert_includes(robot_name_guard, "arg('profile_name')")
    assert_includes(robot_name_guard, '.isascii()')
    assert_includes(robot_name_guard, '[0].isalpha()')
    assert_includes(robot_name_guard, ".replace('_', '').isalnum()")
    assert_includes(robot_name_guard, 'else 1 / 0')
    assert_includes(robot_args.fetch('profile_file').fetch('default'),
                    '$(arg validated_profile_name)')
    refute_includes(robot_args.fetch('profile_file').fetch('default'),
                    '$(arg profile_name)')
    assert_includes(robot_args.fetch('robot_config_ns').fetch('default'),
                    'validated_profile_root_ns')
    assert_includes(robot_args.fetch('robot_config_ns').fetch('default'),
                    "arg('validated_profile_name')")
    refute_includes(robot_args.fetch('robot_config_ns').fetch('default'),
                    "arg('profile_name')")
    namespace_guard = robot_args.fetch('validated_robot_config_ns').fetch('value')
    assert_includes(namespace_guard, "arg('robot_config_ns')")
    assert_includes(namespace_guard, "arg('validated_profile_root_ns')")
    assert_includes(namespace_guard, "arg('validated_profile_name')")
    assert_includes(namespace_guard, '==')
    assert_includes(namespace_guard, 'else 1 / 0')

    control_xml = File.read(control_loader)
    %w[profile_root_ns validated_profile_root_ns controller_profile
       validated_controller_profile controller_profile_file trajectory_catalog
       validated_trajectory_catalog trajectory_catalog_file advanced_profile
       validated_advanced_profile advanced_profile_file collision_profile
       validated_collision_profile collision_profile_file].each do |arg|
      assert_match(/<arg name=["']#{arg}["']/, control_xml)
    end
    assert_includes(control_xml, ".startswith('/')")
    assert_includes(control_xml, ".rstrip('/')")
    refute_includes(control_xml, 'command="delete"')
    assert_equal(4, control_xml.scan('clear_params="true"').length)
    assert_equal(4, control_xml.scan('command="load"').length)
    %w[controller trajectory advanced collision].each do |kind|
      assert_match(/<group\s+ns="\$\(arg #{kind}_config_ns\)"\s+clear_params="true">\s*<rosparam\s+command="load"/m,
                   control_xml)
    end
    refute_includes(control_xml, '/space_assembly_controller')

    control_args = launch_args(control_xml)
    {
      'controller_profile' => ['validated_controller_profile', 'controller_profile_file',
                               'controller_config_ns'],
      'trajectory_catalog' => ['validated_trajectory_catalog', 'trajectory_catalog_file',
                               'trajectory_config_ns'],
      'advanced_profile' => ['validated_advanced_profile', 'advanced_profile_file',
                             'advanced_config_ns'],
      'collision_profile' => ['validated_collision_profile', 'collision_profile_file',
                              'collision_config_ns']
    }.each do |raw_name, (validated_name, file_arg, namespace_arg)|
      guard = control_args.fetch(validated_name).fetch('value')
      assert_includes(guard, "arg('#{raw_name}')")
      assert_includes(guard, '.isascii()')
      assert_includes(guard, '[0].isalpha()')
      assert_includes(guard, ".replace('_', '').isalnum()")
      assert_includes(guard, 'else 1 / 0')

      file_default = control_args.fetch(file_arg).fetch('default')
      assert_includes(file_default, "$(arg #{validated_name})")
      refute_includes(file_default, "$(arg #{raw_name})")

      namespace_value = control_args.fetch(namespace_arg).fetch('value')
      assert_includes(namespace_value, "arg('#{validated_name}')")
      refute_includes(namespace_value, "arg('#{raw_name}')")
    end
  end

  def test_namespace_fixtures_are_complete_unrooted_and_distinguishable
    required_keys = %w[arm_id base_frame_id ee_frame_id franka_load
                       ft_compensation_calibration gravity home_joint_position
                       joint_names profile_name schema_version sensor_extrinsics
                       software_torque_limits tcp].sort
    fixture_a = load_yaml('test/fixtures/robot_profile_a.yaml')
    fixture_b = load_yaml('test/fixtures/robot_profile_b.yaml')

    assert_equal(required_keys, fixture_a.keys.sort)
    assert_equal(required_keys, fixture_b.keys.sort)
    refute_equal(fixture_a.fetch('base_frame_id'), fixture_b.fetch('base_frame_id'))
    refute_equal(fixture_a.fetch('tcp'), fixture_b.fetch('tcp'))
    refute_equal(fixture_a.fetch('home_joint_position'), fixture_b.fetch('home_joint_position'))
    refute_equal(fixture_a.fetch('franka_load'), fixture_b.fetch('franka_load'))
  end

  def test_namespace_rostest_checks_complete_nested_profiles_and_category_root
    source = File.read(File.join(PACKAGE_ROOT, 'test/profile_namespace_test.cpp'))

    {
      'arm_id' => /expectString\(profile,\s*"arm_id"/,
      'ee_frame_id' => /expectString\(profile,\s*"ee_frame_id"/,
      'rotation_ee_tcp' => /expectNumberArray\(tcp,\s*"rotation_ee_tcp"/,
      'rotation_tcp_sensor' => /expectNumberArray\(sensor,\s*"rotation_tcp_sensor"/,
      'inertia_com_ee' => /expectNumberArray\(load,\s*"inertia_com_ee"/,
      'center_of_mass_tcp' => /expectNumberArray\(calibration,\s*"center_of_mass_tcp"/,
      'force_bias_tcp' => /expectNumberArray\(calibration,\s*"force_bias_tcp"/,
      'torque_bias_tcp' => /expectNumberArray\(calibration,\s*"torque_bias_tcp"/,
      'max_torque_rate' => /expectNumberArray\(limits,\s*"max_torque_rate"/
    }.each do |field, pattern|
      assert_operator(source.scan(pattern).length, :>=, 2,
                      "rostest must compare #{field} for both fixtures")
    end

    %w[kTcpKeys kSensorExtrinsicKeys kGravityKeys kFrankaLoadKeys
       kFtCalibrationKeys kSoftwareTorqueLimitKeys].each do |key_set|
      assert_includes(source, "EXPECT_EQ(#{key_set}, structKeys(",
                      "rostest must enforce exact nested keys with #{key_set}")
    end

    assert_match(/const std::set<std::string> kFixtureNames\s*=\s*\{\s*"fixture_a",\s*"fixture_b",\s*\};/m,
                 source)
    assert_match(/XmlValue\s+profile_root\s*;/, source)
    assert_match(/getParam\(profile_root_ns,\s*profile_root\)/, source)
    assert_includes(source, 'EXPECT_EQ(kFixtureNames, structKeys(profile_root))')
  end

  def test_cmake_registers_host_contract_and_namespace_rostest
    cmake = File.read(File.join(PACKAGE_ROOT, 'CMakeLists.txt'))
    assert_includes(cmake, 'test/canonical_profile_contract_test.rb')
    assert_match(/add_test\s*\([^)]*canonical_profile_contract/m, cmake)
    assert_includes(cmake, 'test/profile_files_test.rb')
    assert_match(/add_test\s*\([^)]*profile_files/m, cmake)
    assert_includes(cmake, 'find_package(rostest REQUIRED)')
    assert_match(
      /add_rostest_gtest\s*\(\s*profile_namespace_rostest\s+test\/profile_namespace\.test\s+test\/profile_namespace_test\.cpp\s*\)/m,
      cmake
    )
    assert_match(
      /target_compile_features\s*\(\s*profile_namespace_rostest\s+PRIVATE\s+cxx_std_14\s*\)/m,
      cmake
    )
    assert_match(
      /target_link_libraries\s*\(\s*profile_namespace_rostest\s+\$\{catkin_LIBRARIES\}\s*\)/m,
      cmake
    )
  end

  def test_package_declares_namespace_test_dependencies
    package_xml = File.read(File.join(PACKAGE_ROOT, 'package.xml'))
    assert_includes(package_xml, '<test_depend>roscpp</test_depend>')
    assert_includes(package_xml, '<test_depend>rostest</test_depend>')
  end
end
