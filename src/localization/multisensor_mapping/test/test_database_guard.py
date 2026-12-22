"""Fresh mapping must not silently merge with an existing bad database."""
import importlib.util
from pathlib import Path
from tempfile import TemporaryDirectory
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext


def main():
    path=Path(get_package_share_directory('multisensor_mapping'))/'launch/mapping.launch.py'
    spec=importlib.util.spec_from_file_location('mapping_launch_guard',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    with TemporaryDirectory() as directory:
        database=Path(directory)/'map.db'
        context=LaunchContext();context.launch_configurations.update(database_path=str(database),resume_mapping='false')
        assert module.check_database(context)==[] and not database.exists()
        database.write_bytes(b'preserved')
        try:
            module.check_database(context)
            raise AssertionError('Existing database was accepted silently')
        except RuntimeError as error:
            assert 'already exists' in str(error)
        assert database.read_bytes()==b'preserved'
        context.launch_configurations['resume_mapping']='true'
        assert module.check_database(context)==[]
    print('PASS new database allowed, existing database refused without modification, explicit resume allowed')


if __name__=='__main__':
    main()
