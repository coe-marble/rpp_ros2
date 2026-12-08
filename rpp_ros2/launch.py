"""ROS launch substitutions for RPP script runtimes."""

from launch import Substitution
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.utilities import prefix_namespace

from rpp_py.data_manager import DataManager


class ScriptRuntimePrefix(Substitution):
    """Resolve the ROS interface prefix from a workspace's script description."""

    def __init__(self, workspace, library, script, *, configuration="", namespace=""):
        super().__init__()
        self._workspace = normalize_to_list_of_substitutions(workspace)
        self._library = normalize_to_list_of_substitutions(library)
        self._script = normalize_to_list_of_substitutions(script)
        self._configuration = normalize_to_list_of_substitutions(configuration)
        self._namespace = normalize_to_list_of_substitutions(namespace)

    def perform(self, context):
        namespace = prefix_namespace(
            context.launch_configurations.get("ros_namespace"),
            perform_substitutions(context, self._namespace),
        )
        return DataManager(
            workspace_path=perform_substitutions(context, self._workspace),
        ).resolve_script_runtime_settings(
            perform_substitutions(context, self._library),
            perform_substitutions(context, self._script),
            configuration_name=perform_substitutions(context, self._configuration),
            namespace_name=namespace or "",
        ).interface_prefix
