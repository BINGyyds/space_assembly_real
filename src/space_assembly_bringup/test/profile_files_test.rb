#!/usr/bin/env ruby

require 'minitest/autorun'

class ProfileFilesTest < Minitest::Test
  PACKAGE_ROOT = File.expand_path('..', __dir__)

  REQUIRED_PROFILES = %w[
    config/robots/panda_attachment_v1.yaml
    config/controllers/classical_default.yaml
    config/controllers/se3_default.yaml
    config/trajectories/default_profiles.yaml
    config/advanced/controller_numerics.yaml
    config/recording/experiment.yaml
    config/recording/trajectory_tracking.yaml
    config/collision/panda_conservative_v1.yaml
  ].freeze

  def test_canonical_profile_files_exist
    missing = REQUIRED_PROFILES.reject do |relative_path|
      File.file?(File.join(PACKAGE_ROOT, relative_path))
    end

    assert_empty(missing, "missing canonical profiles: #{missing.join(', ')}")
  end
end
