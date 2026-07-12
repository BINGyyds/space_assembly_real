#!/usr/bin/env ruby

require 'minitest/autorun'
require 'rexml/document'
require 'rexml/xpath'

class LegacyLaunchMigrationTest < Minitest::Test
  PACKAGE_ROOT = File.expand_path('..', __dir__)

  LEGACY_FILE_ARGS = {
    'control_stack.launch' =>
      %w[controller_config impedance_config planner_config contact_wrench_config],
    'hardware.launch' => %w[franka_load_config],
    'planner_command.launch' => %w[planner_config],
    'reset_home.launch' => %w[reset_config],
    'ft_sensor_calibration.launch' => %w[config],
    'ft_sensor_contact_wrench_publisher.launch' => %w[config],
    'ft_sensor_joint_pose_calibration.launch' => %w[config],
    'experiment_recording.launch' => %w[config],
    'trajectory_tracking_recording.launch' => %w[config]
  }.freeze

  LEGACY_LOAD_NAMESPACES = {
    ['control_stack.launch', 'controller_config'] =>
      '/space_assembly/legacy/controller_config',
    ['control_stack.launch', 'impedance_config'] =>
      '/space_assembly/legacy/impedance_config',
    ['control_stack.launch', 'planner_config'] =>
      '/space_assembly/legacy/cartesian_planner/config',
    ['hardware.launch', 'franka_load_config'] =>
      '/space_assembly/legacy/franka_load_config',
    ['planner_command.launch', 'planner_config'] =>
      '/space_assembly/legacy/planner_command_sender/config',
    ['reset_home.launch', 'reset_config'] =>
      '/space_assembly/legacy/reset_home_config',
    ['ft_sensor_calibration.launch', 'config'] =>
      '/space_assembly/legacy/ft_sensor_calibration_config',
    ['ft_sensor_contact_wrench_publisher.launch', 'config'] =>
      '/space_assembly/legacy/ft_sensor_contact_wrench_config',
    ['ft_sensor_joint_pose_calibration.launch', 'config'] =>
      '/space_assembly/legacy/ft_sensor_joint_pose_calibration_config',
    ['experiment_recording.launch', 'config'] =>
      '/space_assembly/legacy/experiment_recording/config',
    ['trajectory_tracking_recording.launch', 'config'] =>
      '/space_assembly/legacy/trajectory_tracking_recording/config'
  }.freeze

  def launch_document(name)
    path = File.join(PACKAGE_ROOT, 'launch', name)
    assert(File.file?(path), "missing launch/#{name}")
    REXML::Document.new(File.read(path))
  end

  def direct_arg(document, name)
    document.root.elements.to_a('arg').find do |element|
      element.attributes['name'] == name
    end
  end

  def nodes(document, type)
    REXML::XPath.match(document, "//node[@type='#{type}']")
  end

  def node_param(node, name)
    node.elements.to_a('param').find do |element|
      element.attributes['name'] == name
    end
  end

  def global_param(document, name)
    REXML::XPath.match(document, '//param').find do |element|
      element.attributes['name'].to_s.delete_prefix('/') ==
        name.to_s.delete_prefix('/')
    end
  end

  def legacy_load(document, argument_name)
    REXML::XPath.match(document, '//rosparam').find do |element|
      element.attributes['file'] == "$(arg #{argument_name})"
    end
  end

  def clear_group(document, namespace)
    REXML::XPath.match(document, '//group').find do |element|
      element.attributes['ns'] == namespace &&
        element.attributes['clear_params'] == 'true'
    end
  end

  def test_every_legacy_file_argument_defaults_to_empty
    LEGACY_FILE_ARGS.each do |launch_name, argument_names|
      document = launch_document(launch_name)
      argument_names.each do |argument_name|
        argument = direct_arg(document, argument_name)
        refute_nil(argument, "#{launch_name} missing #{argument_name}")
        assert_equal('', argument.attributes['default'],
                     "#{launch_name} #{argument_name} must be opt-in")
      end
    end
  end

  def test_legacy_files_load_only_when_explicit_and_into_separate_namespaces
    LEGACY_LOAD_NAMESPACES.each do |(launch_name, argument_name), namespace|
      document = launch_document(launch_name)
      load = legacy_load(document, argument_name)
      refute_nil(load, "#{launch_name} does not load explicit #{argument_name}")
      assert_equal("$(eval arg('#{argument_name}') != '')",
                   load.attributes['if'])
      assert_equal(namespace, load.parent.attributes['ns'])
      assert_equal('true', load.parent.attributes['clear_params'])
      assert_equal('load', load.attributes['command'])
    end

    control = launch_document('control_stack.launch')
    refute_equal(
      legacy_load(control, 'controller_config').parent.attributes['ns'],
      legacy_load(control, 'impedance_config').parent.attributes['ns'],
      'full controller config and impedance override must never overlay'
    )
  end

  def test_every_legacy_load_clears_its_owned_namespace_before_loading
    LEGACY_LOAD_NAMESPACES.each do |(launch_name, argument_name), namespace|
      document = launch_document(launch_name)
      load = legacy_load(document, argument_name)
      refute_nil(load)
      group = load.parent
      assert_equal('group', group.name,
                   "#{launch_name} #{argument_name} must load inside a group")
      assert_equal(namespace, group.attributes['ns'])
      assert_equal('true', group.attributes['clear_params'])
      assert_nil(group.attributes['if'],
                 'legacy tree must be cleared even when no file is selected')
      assert_equal("$(eval arg('#{argument_name}') != '')",
                   load.attributes['if'])
    end
  end

  def test_override_roots_are_cleared_and_only_explicit_scalars_are_written
    expectations = {
      'control_stack.launch' =>
        ['/space_assembly/overrides/space_assembly_controller',
         %w[control_frame]],
      'planner_command.launch' =>
        ['/space_assembly/overrides/planner_command_sender',
         %w[controller_name controller_manager_ns command_id
            trajectory_profile profile_name mode target_type hold_last_point
            relative_delta_body]],
      'ft_sensor_calibration.launch' =>
        ['/space_assembly/overrides/ft_sensor_calibrator',
         %w[mode sensor_id_override]],
      'ft_sensor_joint_pose_calibration.launch' =>
        ['/space_assembly/overrides/ft_sensor_joint_pose_calibrator',
         %w[sensor_id_override]],
      'experiment_recording.launch' =>
        ['/space_assembly/overrides/experiment_recorder', %w[run_id]]
    }

    expectations.each do |launch_name, (namespace, argument_names)|
      document = launch_document(launch_name)
      refute_nil(clear_group(document, namespace),
                 "#{launch_name} must clear #{namespace}")
      argument_names.each do |argument_name|
        argument = direct_arg(document, argument_name)
        refute_nil(argument, "#{launch_name} missing #{argument_name}")
        assert_equal('', argument.attributes['default'],
                     "#{launch_name} #{argument_name} must be opt-in")
        parameter = REXML::XPath.match(document, '//param|//rosparam').find do |entry|
          entry.attributes['name'] == argument_name ||
            entry.attributes['param'] == argument_name ||
            entry.attributes['name'].to_s.end_with?("/#{argument_name}") ||
            entry.attributes['param'].to_s.end_with?("/#{argument_name}")
        end
        refute_nil(parameter,
                   "#{launch_name} must materialize explicit #{argument_name}")
        assert_equal("$(eval arg('#{argument_name}') != '')",
                     parameter.attributes['if'])
      end
    end
  end

  def test_controller_parameter_tree_is_cleared_before_each_start
    document = launch_document('control_stack.launch')
    group = clear_group(document, '/space_assembly_controller')
    refute_nil(group)
    assert_equal('space_assembly_control/Controller',
                 global_param(document,
                              'space_assembly_controller/type')
                   &.attributes&.[]('value'))
    refute_nil(clear_group(
                 document,
                 '/space_assembly/overrides/planner_command_sender'
               ), 'control stack must discard stale command overrides')
  end

  def test_control_stack_keeps_plugin_identity_and_separates_all_sources
    document = launch_document('control_stack.launch')

    type = global_param(document, 'space_assembly_controller/type')
    refute_nil(type, 'ros_control plugin type must not depend on legacy YAML')
    assert_equal('space_assembly_control/Controller', type.attributes['value'])

    controller = {
      'controller_config_ns' => '$(arg controller_config_ns)',
      'advanced_config_ns' => '$(arg advanced_config_ns)',
      'collision_config_ns' => '$(arg collision_config_ns)',
      'legacy_controller_config_ns' =>
        '/space_assembly/legacy/controller_config/space_assembly_controller',
      'legacy_impedance_config_ns' =>
        '/space_assembly/legacy/impedance_config/space_assembly_controller'
    }
    controller.each do |name, value|
      parameter = global_param(document, "space_assembly_controller/#{name}")
      refute_nil(parameter, "controller missing #{name}")
      assert_equal(value, parameter.attributes['value'])
    end
    assert_equal("$(eval arg('controller_config') != '')",
                 global_param(document,
                              'space_assembly_controller/legacy_controller_config_ns')
                   .attributes['if'])
    assert_equal("$(eval arg('impedance_config') != '')",
                 global_param(document,
                              'space_assembly_controller/legacy_impedance_config_ns')
                   .attributes['if'])

    control_frame = global_param(
      document,
      '/space_assembly/overrides/space_assembly_controller/control_frame'
    )
    feedback = global_param(
      document,
      '/space_assembly/overrides/space_assembly_controller/external_wrench_feedback/enabled'
    )
    refute_nil(control_frame)
    refute_nil(feedback)
    assert_nil(global_param(
                 document,
                 'space_assembly_controller/external_wrench_feedback/enabled'
               ))

    catalog = direct_arg(document, 'trajectory_catalog')
    refute_nil(catalog)
    assert_equal('default_profiles', catalog.attributes['default'])
    planner = nodes(document, 'cartesian_planner').first
    assert_equal('$(arg trajectory_config_ns)',
                 node_param(planner, 'trajectory_config_ns')&.attributes&.[]('value'))
    assert_equal('/space_assembly/legacy/cartesian_planner/config',
                 node_param(planner, 'legacy_planner_config_ns')
                   &.attributes&.[]('value'))
  end

  def test_planner_command_distinguishes_catalog_profile_legacy_alias_and_overrides
    document = launch_document('planner_command.launch')

    assert_equal('default_profiles',
                 direct_arg(document, 'trajectory_catalog')&.attributes&.[]('default'))
    assert_equal('',
                 direct_arg(document, 'trajectory_profile')&.attributes&.[]('default'))
    assert_equal('', direct_arg(document, 'profile_name')&.attributes&.[]('default'),
                 'profile_name is a legacy alias and must not select by default')

    node = nodes(document, 'planner_command_sender').first
    {
      'trajectory_config_ns' => '$(arg trajectory_config_ns)',
      'legacy_planner_config_ns' =>
        '/space_assembly/legacy/planner_command_sender/config',
      'override_config_ns' =>
        '/space_assembly/overrides/planner_command_sender'
    }.each do |name, value|
      assert_equal(value, node_param(node, name)&.attributes&.[]('value'),
                   "planner command sender missing #{name}")
    end
    assert_empty(node.elements.to_a('param').select do |parameter|
      parameter.attributes['name'].to_s.start_with?('command_sender/')
    end, 'explicit command values must not remain in the node private tree')

    legacy_alias = global_param(
      document,
      '/space_assembly/overrides/planner_command_sender/profile_name'
    )
    refute_nil(legacy_alias)
    assert_equal("$(eval arg('profile_name') != '')",
                 legacy_alias.attributes['if'])
    assert_equal('$(arg profile_name)', legacy_alias.attributes['value'])

    trajectory_override = global_param(
      document,
      '/space_assembly/overrides/planner_command_sender/trajectory_profile'
    )
    refute_nil(trajectory_override)
    assert_equal("$(eval arg('trajectory_profile') != '')",
                 trajectory_override.attributes['if'])
    assert_equal('$(arg trajectory_profile)',
                 trajectory_override.attributes['value'])
    {
      'controller_name' => '$(arg controller_name)',
      'controller_manager_ns' => '$(arg controller_manager_ns)',
      'command_id' => '$(arg command_id)',
      'mode' => '$(arg mode)',
      'target_type' => '$(arg target_type)',
      'hold_last_point' => '$(arg hold_last_point)'
    }.each do |name, value|
      parameter = global_param(
        document,
        "/space_assembly/overrides/planner_command_sender/#{name}"
      )
      assert_equal(value, parameter&.attributes&.[]('value'))
      assert_equal("$(eval arg('#{name}') != '')",
                   parameter&.attributes&.[]('if'))
    end
  end

  def test_recorders_load_canonical_profiles_without_legacy_overlay
    {
      'experiment_recording.launch' => ['experiment', 'experiment_recorder'],
      'trajectory_tracking_recording.launch' =>
        ['trajectory_tracking', 'trajectory_tracking_recorder']
    }.each do |launch_name, (profile_name, node_type)|
      document = launch_document(launch_name)
      assert_equal(profile_name,
                   direct_arg(document, 'recording_profile')
                     &.attributes&.[]('default'))
      assert_includes(direct_arg(document, 'recording_profile_file')
                        &.attributes&.[]('default').to_s,
                      'config/recording/$(arg validated_recording_profile).yaml')
      canonical_load = REXML::XPath.match(document, '//group/rosparam').find do |load|
        load.attributes['file'] == '$(arg recording_profile_file)'
      end
      refute_nil(canonical_load)
      assert_equal('$(arg recording_config_ns)',
                   canonical_load.parent.attributes['ns'])
      assert_equal('true', canonical_load.parent.attributes['clear_params'])

      node = nodes(document, node_type).first
      assert_equal('$(arg recording_config_ns)',
                   node_param(node, 'recording_config_ns')
                     &.attributes&.[]('value'))
      assert_equal(
        "/space_assembly/legacy/#{launch_name.delete_suffix('.launch')}/config",
        node_param(node, 'legacy_recording_config_ns')
          &.attributes&.[]('value')
      )
    end
  end

  def test_other_legacy_consumers_receive_only_absolute_legacy_namespaces
    expectations = {
      'hardware.launch' =>
        ['set_franka_load', 'legacy_franka_load_config_ns',
         '/space_assembly/legacy/franka_load_config/set_franka_load'],
      'reset_home.launch' =>
        ['reset_home', 'legacy_config_ns',
         '/space_assembly/legacy/reset_home_config/reset_home'],
      'ft_sensor_calibration.launch' =>
        ['ft_sensor_calibrator', 'legacy_config_ns',
         '/space_assembly/legacy/ft_sensor_calibration_config/ft_sensor_calibrator'],
      'ft_sensor_contact_wrench_publisher.launch' =>
        ['ft_sensor_contact_wrench_publisher', 'legacy_config_ns',
         '/space_assembly/legacy/ft_sensor_contact_wrench_config/ft_sensor_contact_wrench_publisher'],
      'ft_sensor_joint_pose_calibration.launch' =>
        ['ft_sensor_joint_pose_calibrator', 'legacy_config_ns',
         '/space_assembly/legacy/ft_sensor_joint_pose_calibration_config/ft_sensor_joint_pose_calibrator']
    }

    expectations.each do |launch_name, (node_type, parameter_name, value)|
      document = launch_document(launch_name)
      node = nodes(document, node_type).first
      parameter = node_param(node, parameter_name)
      refute_nil(parameter, "#{launch_name} missing #{parameter_name}")
      assert_equal(value, parameter.attributes['value'])
      assert_equal("$(eval arg('#{LEGACY_FILE_ARGS.fetch(launch_name).first}') != '')",
                   parameter.attributes['if'])
    end
  end

  def test_legacy_launches_cannot_restore_collision_scalars_or_feedback_bypass
    launch_text = LEGACY_FILE_ARGS.keys.uniq.map do |launch_name|
      File.read(File.join(PACKAGE_ROOT, 'launch', launch_name))
    end.join("\n")

    refute_match(/<param[^>]+name=["'][^"']*(?:torque_threshold|force_threshold|collision_behavior\/configure)/,
                 launch_text)
    refute_match(/external_wrench_feedback[^>]+value=["']true["']/,
                 launch_text)

    hardware = launch_document('hardware.launch')
    set_load = nodes(hardware, 'set_franka_load').first
    assert_equal('true', set_load.attributes['required'])
    assert_nil(set_load.attributes['if'])
    assert_nil(set_load.attributes['unless'])
  end

  def test_control_stack_prints_one_fixed_resolved_configuration_summary
    document = launch_document('control_stack.launch')
    summary_nodes = nodes(document, 'print_resolved_config')
    assert_equal(1, summary_nodes.length)
    node = summary_nodes.first
    {
      'robot_config_ns' => '$(arg robot_config_ns)',
      'controller_config_ns' => '$(arg controller_config_ns)',
      'advanced_config_ns' => '$(arg advanced_config_ns)',
      'collision_config_ns' => '$(arg collision_config_ns)',
      'trajectory_config_ns' => '$(arg trajectory_config_ns)',
      'override_config_ns' =>
        '/space_assembly/overrides/space_assembly_controller',
      'trajectory_override_ns' =>
        '/space_assembly/overrides/planner_command_sender',
      'interface_namespace' => '$(arg interface_namespace)'
    }.each do |name, value|
      assert_equal(value, node_param(node, name)&.attributes&.[]('value'),
                   "resolved summary missing #{name}")
    end
    %w[legacy_controller_config_ns legacy_impedance_config_ns
       legacy_planner_config_ns].each do |name|
      refute_nil(node_param(node, name), "resolved summary missing #{name}")
    end
  end

  def test_cmake_registers_legacy_launch_contract
    cmake = File.read(File.join(PACKAGE_ROOT, 'CMakeLists.txt'))
    assert_includes(cmake, 'test/legacy_launch_migration_test.rb')
    assert_match(/add_test\s*\([^)]*legacy_launch_migration_contract/m, cmake)
  end
end
